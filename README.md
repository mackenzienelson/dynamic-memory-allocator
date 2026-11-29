# Dynamic Memory Allocator

A from-scratch implementation of `malloc`, `free`, `realloc`, and `calloc` in C, built as a drop-in replacement for the system heap allocator. Achieved **60/60** on the course grading harness with **67% heap utilization**.

## Overview

Standard allocators face a fundamental tension between throughput (speed of individual calls) and utilization (how efficiently the heap is used). This implementation tackles both through two key techniques:

**Segregated free lists** — Free blocks are organized into 10 doubly-linked lists by size class (powers of two from 32 bytes up). `malloc` searches from the matching class upward, finding a fit in O(1) for the common case instead of scanning the entire heap.

**Footer optimization** — Allocated blocks carry no footer, reducing per-allocation overhead from 16 bytes to 8. This is made possible by storing a "previous block allocated" bit in every block header, so the coalescer never needs to read the left neighbor's footer to decide whether to merge.

## Implementation Details

### Block Layout

```
Allocated:  [ header 8B | payload ... ]
Free:       [ header 8B | prev* 8B | next* 8B | ... | footer 8B ]
```

The 8-byte header encodes the block size (upper 60 bits) plus two flags in the low bits:
- **bit 0** — this block is allocated
- **bit 1** — the physically preceding block is allocated

### Heap Structure

```
[ 8B padding | block | block | ... | 8B epilogue ]
```

The padding keeps every payload 16-byte aligned. The epilogue is a zero-size, always-allocated sentinel that eliminates boundary special-cases: every block always has a valid header to its right, and bit 1 of the epilogue tracks whether the final real block is allocated.

### malloc

1. Round `size + 8` (header) up to a 16-byte multiple, minimum 32 bytes
2. First-fit search from the matching size class upward
3. Split the found block if the remainder would be ≥ 32 bytes
4. If no free block fits: grow the last block in place (if it is free) to request only the missing bytes, otherwise extend the heap with `sbrk`

### free

1. Coalesce right: if the right neighbor is free, merge immediately
2. Coalesce left: if bit 1 of this block's header says the left neighbor is free, read its footer and merge
3. Update header, footer, and the right neighbor's prev-alloc bit
4. Insert the merged block into its size-class list (LIFO)

### realloc

Returns the original pointer unchanged when the block already fits. Otherwise allocates a new block, copies the payload, and frees the old block.

## Results

| Metric | Score |
|---|---|
| Correctness | 60 / 60 |
| Heap utilization | 67.2% |
| Throughput | ~39,900 Kops/sec (~1.6× the course reference benchmark) |

## Building

```bash
make          # builds mdriver (the grading harness)
./mdriver -v  # run all traces with verbose output
```

The only file you need to modify or review is `mm.c`. All other files are part of the testing harness.

## Key Files

| File | Description |
|---|---|
| `mm.c` | Allocator implementation (this project) |
| `mm.h` | Public interface |
| `memlib.c/h` | Simulated heap (`mm_sbrk`, `mm_heap_lo/hi`) |
| `mdriver.c` | Grading driver — runs trace files and reports utilization/throughput |
| `traces/` | Allocation trace files derived from real programs |

## Acknowledgments

Built with [Neha Valamkonda](https://github.com/nehavalamkonda) for CMPSC 473 (Operating Systems) at Penn State, Fall 2026. The testing harness (`mdriver`, `memlib`, traces) was provided by the course and is based on the CS:APP malloc lab.
