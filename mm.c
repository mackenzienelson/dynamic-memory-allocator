/*
 * mm.c
 *
 * Authors: Mackenzie Nelson, Neha Valamkonda
 *
 * Dynamic memory allocator using segregated explicit free lists with
 * boundary-tag coalescing and a footer optimization for allocated blocks.
 *
 * ── Block layout ────────────────────────────────────────────────────────────
 *
 * Every block is a multiple of 16 bytes and at least 32 bytes. The low 4 bits
 * of each 8-byte header are reserved for flags:
 *   bit 0 — this block is allocated
 *   bit 1 — the physically preceding block is allocated
 *
 * Allocated block:  [ header 8B | payload ... ]
 * Free block:       [ header 8B | prev* 8B | next* 8B | ... | footer 8B ]
 *
 * Allocated blocks carry no footer. A footer is only needed when coalescing
 * with a free left neighbor, and bit 1 of the right neighbor's header already
 * tells us whether the left block is free, so we can skip the footer entirely
 * for allocated blocks, reducing overhead to 8 bytes per allocation.
 *
 * ── Heap layout ─────────────────────────────────────────────────────────────
 *
 * [ 8B padding | blocks ... | 8B epilogue header ]
 *
 * The 8-byte padding aligns every payload to 16 bytes. The epilogue is a
 * zero-size, always-allocated sentinel so that the right-neighbor pointer is
 * always valid; its bit 1 tracks whether the last real block is allocated.
 * This eliminates all boundary special-cases in malloc and free.
 *
 * ── Free lists ──────────────────────────────────────────────────────────────
 *
 * Free blocks are organized into 10 segregated doubly-linked lists, one per
 * size class. Classes are powers of two (≤32, ≤64, ≤128, … , unbounded).
 * The prev/next pointers live in the first 16 bytes of a free block's payload.
 * Freed blocks are inserted at the front of their list (LIFO).
 *
 * ── malloc ──────────────────────────────────────────────────────────────────
 *
 * Requested size is rounded up to header + payload, minimum 32 bytes,
 * aligned to 16. We search from the matching size class upward, taking the
 * first fit. Blocks are split when the remainder is ≥ 32 bytes. If no free
 * block fits and the last heap block is free, we grow it in place (requesting
 * only the missing bytes). Otherwise we extend the heap with mm_sbrk.
 *
 * ── free ────────────────────────────────────────────────────────────────────
 *
 * Clears the allocated bit, then immediately coalesces with free neighbors.
 * The right neighbor is found by this block's size field. The left neighbor
 * is consulted only when bit 1 of this block's header says it is free; its
 * footer gives the size needed to find its payload pointer. Any merged free
 * block is re-inserted into the appropriate size-class list.
 *
 * ── realloc ─────────────────────────────────────────────────────────────────
 *
 * NULL oldptr → malloc. size 0 → free. If the existing block already fits,
 * return it unchanged. Otherwise malloc a new block, copy the payload, and
 * free the old block.
 */

#include <assert.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <stdint.h>
#include <stdbool.h>

#include "mm.h"
#include "memlib.h"

/*
 * Uncomment to enable debug output and heap-checker assertions.
 * Must be disabled before submission / benchmarking.
 */
// #define DEBUG

#ifdef DEBUG
#define dbg_printf(...) printf(__VA_ARGS__)
#define dbg_assert(...) assert(__VA_ARGS__)
#else
#define dbg_printf(...)
#define dbg_assert(...)
#endif

#ifdef DRIVER
#define malloc  mm_malloc
#define free    mm_free
#define realloc mm_realloc
#define calloc  mm_calloc
#define memset  mm_memset
#define memcpy  mm_memcpy
#endif

#define ALIGNMENT  16
#define NUM_CLASSES 10

/* One free-list head per size class; NULL means the class is empty. */
static void *free_list_head[NUM_CLASSES] = {NULL};

/* ── Size-class helpers ─────────────────────────────────────────────────── */

/*
 * Maps a block size to its size-class index. Classes double from 32 upward;
 * index NUM_CLASSES-1 is a catch-all for the largest sizes.
 */
static int get_class(size_t size)
{
    int index = 0;
    size_t limit = 32;

    while (index < NUM_CLASSES - 1 && size > limit) {
        limit *= 2;
        index++;
    }
    return index;
}

/* ── Block-word helpers ─────────────────────────────────────────────────── */

static size_t align(size_t x)
{
    return ALIGNMENT * ((x + ALIGNMENT - 1) / ALIGNMENT);
}

/* Pack a size and two flag bits into a header/footer word. */
static uint64_t pack(size_t size, bool alloc, bool prev_alloc)
{
    return (uint64_t)size | (alloc ? 1 : 0) | (prev_alloc ? 2 : 0);
}

/* bp always points to the payload; the header sits 8 bytes before it. */
static uint64_t *header_ptr(void *bp)
{
    return (uint64_t *)((char *)bp - 8);
}

/* Footer is at the end of a free block: bp + size - 16 (past header+footer). */
static uint64_t *footer_ptr(void *bp, size_t size)
{
    return (uint64_t *)((char *)bp + size - 16);
}

static size_t get_size(uint64_t word)
{
    return word & ~(size_t)0xF;
}

static bool get_alloc(uint64_t word)
{
    return (word & 0x1) != 0;
}

static bool get_prev_alloc(uint64_t word)
{
    return (word & 0x2) != 0;
}

/*
 * Flip the prev-alloc bit in bp's header without touching the rest.
 * Called whenever a block's allocation status changes.
 */
static void set_prev_alloc(void *bp, bool prev_alloc)
{
    uint64_t *hdr = header_ptr(bp);
    if (prev_alloc)
        *hdr |= 2;
    else
        *hdr &= ~(uint64_t)2;
}

/* Physical neighbors — both return payload pointers. */
static void *next_block(void *bp, size_t size)
{
    return (char *)bp + size;
}

static void *prev_block(void *bp)
{
    /* The left neighbor's footer is 16 bytes before our payload start. */
    size_t prev_size = get_size(*(uint64_t *)((char *)bp - 16));
    return (char *)bp - prev_size;
}

/* Free-block linked-list pointer accessors. */
static void **next_ptr(void *bp) { return (void **)((char *)bp + 8); }
static void **prev_ptr(void *bp) { return (void **)bp; }

/* ── Free-list operations ───────────────────────────────────────────────── */

/* LIFO insert at the head of the appropriate size-class list. */
static void insert_free_block(void *bp)
{
    size_t size = get_size(*header_ptr(bp));
    int idx = get_class(size);

    *prev_ptr(bp) = NULL;
    *next_ptr(bp) = free_list_head[idx];

    if (free_list_head[idx] != NULL)
        *prev_ptr(free_list_head[idx]) = bp;

    free_list_head[idx] = bp;
}

/* Splice bp out of its size-class list. */
static void remove_free_block(void *bp)
{
    size_t size = get_size(*header_ptr(bp));
    int idx = get_class(size);

    void *prev = *prev_ptr(bp);
    void *next = *next_ptr(bp);

    if (prev != NULL)
        *next_ptr(prev) = next;
    else
        free_list_head[idx] = next;

    if (next != NULL)
        *prev_ptr(next) = prev;
}

/* ── Public allocator interface ─────────────────────────────────────────── */

/*
 * mm_init — set up the initial empty heap.
 *
 * We allocate 16 bytes: 8 for alignment padding and 8 for the epilogue
 * header. The epilogue is marked allocated with prev_alloc=true so that
 * the first real block inherits a sane bit-1 value.
 */
bool mm_init(void)
{
    for (int i = 0; i < NUM_CLASSES; i++)
        free_list_head[i] = NULL;

    void *start = mm_sbrk(16);
    if (start == (void *)-1)
        return false;

    /* Epilogue lives at start+8; size=0, alloc=1, prev_alloc=1. */
    *(uint64_t *)((char *)start + 8) = pack(0, true, true);
    return true;
}

/*
 * malloc — first-fit search across segregated free lists, with heap extension.
 *
 * We search from the matching class upward. On a hit the block is split
 * when the remainder would be ≥ 32 bytes; otherwise the whole block is used.
 * Before extending the heap we check whether the last block is free and grow
 * it in place, requesting only the bytes that are missing.
 */
void *malloc(size_t size)
{
    if (size == 0 || size > ((size_t)1 << 40))
        return NULL;

    size_t block_size = align(size + 8);
    if (block_size < 32)
        block_size = 32;

    /* Search free lists from the matching class upward. */
    for (int i = get_class(block_size); i < NUM_CLASSES; i++) {
        void *bp = free_list_head[i];

        while (bp != NULL) {
            size_t free_sz = get_size(*header_ptr(bp));

            if (free_sz >= block_size) {
                remove_free_block(bp);
                bool prev_alloc = get_prev_alloc(*header_ptr(bp));
                size_t remainder = free_sz - block_size;

                if (remainder >= 32) {
                    /* Split: allocate the front, return the tail to the list. */
                    *header_ptr(bp) = pack(block_size, true, prev_alloc);

                    void *tail = (char *)bp + block_size;
                    uint64_t tail_word = pack(remainder, false, true);
                    *header_ptr(tail) = tail_word;
                    *footer_ptr(tail, remainder) = tail_word;
                    insert_free_block(tail);
                } else {
                    /* Remainder too small to split; hand out the whole block. */
                    *header_ptr(bp) = pack(free_sz, true, prev_alloc);
                    set_prev_alloc(next_block(bp, free_sz), true);
                }

                return bp;
            }

            bp = *next_ptr(bp);
        }
    }

    /*
     * No free block fit. If the last heap block is free, grow it in place
     * rather than appending a brand-new block — saves fragmentation.
     */
    uint64_t *epilogue = (uint64_t *)((char *)mm_heap_hi() - 7);
    if (!get_prev_alloc(*epilogue)) {
        size_t last_size = get_size(*(epilogue - 1));
        void  *last_bp   = (char *)epilogue - last_size + 8;
        bool   last_prev = get_prev_alloc(*header_ptr(last_bp));

        if (mm_sbrk((intptr_t)(block_size - last_size)) == (void *)-1)
            return NULL;

        remove_free_block(last_bp);
        *header_ptr(last_bp) = pack(block_size, true, last_prev);
        *header_ptr(next_block(last_bp, block_size)) = pack(0, true, true);
        return last_bp;
    }

    /* Extend the heap by exactly block_size bytes. */
    void *new_bp = mm_sbrk((intptr_t)block_size);
    if (new_bp == (void *)-1)
        return NULL;

    bool prev_alloc = get_prev_alloc(*header_ptr(new_bp));
    *header_ptr(new_bp) = pack(block_size, true, prev_alloc);
    *header_ptr(next_block(new_bp, block_size)) = pack(0, true, true);

    return new_bp;
}

/*
 * free — release a block and coalesce with any free neighbors.
 *
 * We always check the right neighbor (bit 0 of its header). We check the
 * left neighbor only when bit 1 of this block's header says it is free,
 * avoiding an extra memory read in the common case.
 */
void free(void *ptr)
{
    if (ptr == NULL)
        return;

    size_t size = get_size(*header_ptr(ptr));
    void  *bp   = ptr;

    /* Coalesce right. */
    void    *right_bp  = next_block(bp, size);
    uint64_t right_hdr = *header_ptr(right_bp);
    if (!get_alloc(right_hdr)) {
        remove_free_block(right_bp);
        size += get_size(right_hdr);
    }

    /* Coalesce left (only if the prev-alloc bit says the left block is free). */
    if (!get_prev_alloc(*header_ptr(bp))) {
        void    *left_bp  = prev_block(bp);
        uint64_t left_hdr = *header_ptr(left_bp);
        remove_free_block(left_bp);
        size += get_size(left_hdr);
        bp = left_bp;
    }

    bool prev_alloc = get_prev_alloc(*header_ptr(bp));
    uint64_t free_word = pack(size, false, prev_alloc);
    *header_ptr(bp) = free_word;
    *footer_ptr(bp, size) = free_word;

    /* Inform the right neighbor that its left side is now free. */
    set_prev_alloc(next_block(bp, size), false);

    insert_free_block(bp);
}

/*
 * realloc — resize an existing allocation.
 *
 * Returns the same pointer unchanged when the block already fits, avoiding
 * an unnecessary copy. For genuinely larger requests we malloc-copy-free.
 */
void *realloc(void *oldptr, size_t size)
{
    if (oldptr == NULL)
        return malloc(size);

    if (size == 0) {
        free(oldptr);
        return NULL;
    }

    size_t old_block   = get_size(*header_ptr(oldptr));
    size_t old_payload = old_block - 8; /* allocated blocks have no footer */

    if (size <= old_payload)
        return oldptr;

    void *newptr = malloc(size);
    if (newptr == NULL)
        return NULL;

    size_t copy_size = (old_payload < size) ? old_payload : size;
    memcpy(newptr, oldptr, copy_size);
    free(oldptr);
    return newptr;
}

/*
 * calloc — provided; not tested by mdriver.
 */
void *calloc(size_t nmemb, size_t size)
{
    size *= nmemb;
    void *ptr = malloc(size);
    if (ptr)
        memset(ptr, 0, size);
    return ptr;
}

/* ── Debug helpers (unused in release builds) ───────────────────────────── */

static bool in_heap(const void *p)
{
    return p <= mm_heap_hi() && p >= mm_heap_lo();
}

static bool aligned(const void *p)
{
    return align((size_t)p) == (size_t)p;
}

/*
 * mm_checkheap — heap consistency checker.
 * Call via mm_checkheap(__LINE__) to include the call site in output.
 * Extend with invariant checks when debugging allocator bugs.
 */
bool mm_checkheap(int line_number)
{
#ifdef DEBUG
    /* Invariants to check:
     *   - Every block in a free list is marked free
     *   - No two adjacent free blocks (coalescing missed one)
     *   - Every free block appears exactly once across all lists
     *   - All payload pointers are 16-byte aligned
     *   - All pointers are within heap bounds
     *   - Header and footer match for every free block
     */
    (void)line_number;
#endif
    return true;
}
