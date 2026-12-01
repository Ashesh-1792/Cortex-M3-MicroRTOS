# Bare-Metal Preemptive & Cooperative Micro-RTOS for ARM Cortex-M3

A lightweight, deterministic real-time operating system engineered from first principles for the **STM32F103RB (ARM Cortex-M3)**.

Built without vendor HAL libraries or dynamic heap allocation (`malloc`), this kernel implements exception-driven context switching, dual-stack privilege isolation, an **O(1) intrusive doubly circular linked-list scheduler**, atomic `LDREX`/`STREX` synchronization, and non-blocking DMA-based UART transmission backed by a circular ring buffer.

---

## Table of Contents

1. [Architectural Overview](#1-architectural-overview)
2. [Memory Geometry and Stack Partitioning](#2-memory-geometry-and-stack-partitioning)
3. [Task Control Block and Intrusive Linked Lists](#3-task-control-block-and-intrusive-linked-lists)
4. [Synthetic Exception Frames](#4-synthetic-exception-frames)
5. [System Bootstrap and Privilege Isolation](#5-system-bootstrap-and-privilege-isolation)
6. [SVC System Call Dispatcher](#6-svc-system-call-dispatcher)
7. [PendSV Context-Switching Engine and Scheduler](#7-pendsv-context-switching-engine-and-scheduler)
8. [Atomic Synchronization](#8-atomic-synchronization)
9. [Preemptive Timekeeping with SysTick](#9-preemptive-timekeeping-with-systick)
10. [Asynchronous USART2 Transmission via DMA](#10-asynchronous-usart2-transmission-via-dma)
11. [Hardware Verification](#11-hardware-verification)

---

## 1. Architectural Overview

### Key Features

- **Intrusive Kernel Queues (O(1)):** Static sentinel-headed doubly circular `ready_list` and `wait_list` using compile-time `offsetof` and `container_of` pointer arithmetic. No dynamic memory allocation and no heap fragmentation.
- **Hybrid Scheduling:** 1 ms preemptive round-robin time-slicing via `SysTick`, cooperative sleeping via `SVC_TASK_YIELD`, spin-yield via `SVC_PENDSV`, and a dedicated `idle_task` fallback when all user tasks are blocked.
- **Dual-Stack and Privilege Isolation:** Kernel exceptions execute in Privileged Handler mode using MSP, while user tasks execute in Unprivileged Thread mode (`CONTROL = 0x03`) using isolated PSP stacks.
- **Non-Blocking DMA Serial Pipeline:** Asynchronous `USART2_TX` transmission through DMA1 Channel 7 and a 256-byte power-of-two circular ring buffer, eliminating CPU polling of the USART transmit register.
- **Atomic Synchronization:** Mutex acquisition using ARMv7-M exclusive access instructions (`LDREX` / `STREXEQ`), `DMB` memory barriers, and GCC early-clobber (`=&r`) constraints.

### Target Hardware and Serial Interface

| Component | Configuration |
|---|---|
| Development board | STMicroelectronics NUCLEO-F103RB |
| Processor core | ARM Cortex-M3 (ARMv7-M architecture) |
| SRAM | 20 KB (`0x20000000`–`0x20005000`) |
| Flash | 128 KB |
| System clock | 8 MHz internal RC oscillator (HSI) |
| Serial interface | USART2 (PA2 TX, PA3 RX) + DMA1 Channel 7 |
| Baud rate | 115200 baud |
| Serial format | 8-N-1 |

### USART2 Baud Rate Derivation

With an 8 MHz peripheral clock and 16× oversampling:

\[
USARTDIV = \frac{8,000,000}{16 \times 115,200}
= 4.3402778
\]

| Field | Calculation | Value |
|---|---|---|
| Mantissa (bits 15:4) | Integer part of USARTDIV | `0x4` |
| Fraction (bits 3:0) | `0.3402778 × 16 ≈ 5` | `0x5` |

```c
usart2->BRR = 0x0045; /* 115200 baud @ 8 MHz */
```

---

## 2. Memory Geometry and Stack Partitioning

The Cortex-M3 uses a full-descending stack model (`STMDB` to push and `LDMIA` to pop). The stack pointer is decremented before storing data, and the stack grows toward lower memory addresses.

### SRAM Address Map (20 KB Total)

| Memory Region | Address Range | Size |
|---|---|---:|
| Kernel / Exception Handler (MSP) | `0x20004800`–`0x20005000` | 2 KB |
| Task 0 Private Stack (PSP) | `0x20004400`–`0x20004800` | 1 KB |
| Task 1 Private Stack (PSP) | `0x20004000`–`0x20004400` | 1 KB |
| Task 2 Private Stack (PSP) | `0x20003C00`–`0x20004000` | 1 KB |
| Task 3 Private Stack (PSP) | `0x20003800`–`0x20003C00` | 1 KB |
| Idle Task Private Stack (PSP) | `0x20003400`–`0x20003800` | 1 KB |
| Static `.data`, `.bss` and DMA Buffer | `0x20000000`–`0x20003400` | 13 KB |

The separation of MSP and PSP provides independent kernel exception handling and task execution stacks.

---

## 3. Task Control Block and Intrusive Linked Lists

Instead of dynamically allocating wrapper nodes using `malloc`, each `TCB_t` embeds a `list_node_t` directly inside its 32-byte structure.

The `ready_list` and `wait_list` use standalone sentinel head nodes initialized to point to themselves rather than `NULL`.

This design allows constant-time insertion and removal while avoiding invalid null-pointer edge cases.

### TCB Memory Layout (32 Bytes)

| Offset | Field | Description |
|---|---|---|
| `0x00` | `psp_value` | Current top-of-stack PSP for the task |
| `0x04` | `task_handler` | Task entry-point function pointer |
| `0x08` | `state` | Task state (`TASK_READY = 0`, `TASK_BLOCK = 1`) |
| `0x0C` | `ticks_to_wait` | Millisecond sleep countdown |
| `0x10`–`0x17` | `node` | Embedded `list_node_t` (`next`, `prev`) |
| `0x18`–`0x1F` | `reserve[2]` | Two 32-bit padding words |

### Recovering the TCB Using `container_of`

Since `ready_list` and `wait_list` maintain pointers to the embedded `list_node_t`, the kernel recovers the enclosing `TCB_t` through compile-time offset arithmetic.

```c
#define container_of(ptr, type, member) \
    ((type *)((uint8_t *)(ptr) - offsetof(type, member)))
```

The scheduler uses two fundamental operations:

- `insert_node()`: Inserts a node at the tail using `list->prev`.
- `remove_node()`: Unlinks a node in O(1) time.

This intrusive linked-list implementation avoids separate node allocations and unnecessary memory overhead.

---

## 4. Synthetic Exception Frames

A newly initialized task has never been preempted. Therefore, `init_single_task_stack()` pre-populates a 16-word (64-byte) synthetic exception frame on each task's private stack.

This allows `PendSV_Handler` and `launch_task_0()` to restore task contexts uniformly.

### Exception Frame Layout

| Frame Component | Size | Contents |
|---|---|---|
| Hardware-saved frame | 8 words (32 bytes) | `xPSR`, `PC`, `LR`, `R12`, `R3`–`R0` |
| Software-saved frame | 8 words (32 bytes) | `R11`–`R4` |

Important initialization details:

- `DUMMY_XPSR = 0x01000000` sets the xPSR Thumb-state T bit. This is required when Tasks 1–3 and the Idle Task launch through PendSV exception return (`EXC_RETURN = 0xFFFFFFFD`) to avoid an INVSTATE UsageFault.
- `((uint32_t)task_handler) | 1U` ensures bit 0 is set when `launch_task_0()` branches to the task handler using `BX R0`.

---

## 5. System Bootstrap and Privilege Isolation

`launch_task_0()` bootstraps Task 0 directly from Privileged Thread mode using MSP.

The initialization sequence is:

1. Double-dereference `current_tcb` to access `user_tasks[0].psp_value`.
2. Restore `R4–R11` using `LDMIA R0!, {R4-R11}` and configure PSP using `MSR PSP, R0`.
3. Write `0x03` to CONTROL:
   - `SPSEL = 1`: Select PSP for Thread mode.
   - `nPRIV = 1`: Enter Unprivileged Thread mode.
4. Execute an `ISB` instruction to synchronize the instruction pipeline after the CONTROL register update.
5. Restore the remaining registers (`R0–R3`, `R12`, and LR).
6. Extract the task PC, discard the synthetic xPSR using `ADD SP, SP, #4`, and branch to `T0_handler` using `BX R0`.

After initialization, user tasks execute in Unprivileged Thread mode on their private PSP stacks, while kernel exception handlers retain privileged access through MSP.

---

## 6. SVC System Call Dispatcher

Since user tasks execute in Unprivileged Thread mode (`nPRIV = 1`), privileged kernel operations are accessed through the Supervisor Call (SVC) exception.

### SVC Exception Handling

1. `SVC_Handler` is implemented as a naked assembly handler.
2. It tests bit 2 of LR using `TST LR, #4` and an `ITE EQ` block to determine whether the exception frame resides on MSP or PSP.
3. The appropriate stack pointer is passed in R0.
4. Execution branches to `SVC_HANDLER_C`, preserving the original `EXC_RETURN`.
5. `SVC_HANDLER_C` reads the stacked PC from `sram_addr[6]` and extracts the 8-bit SVC immediate:

```c
svc_number = ((uint8_t *)pc_value)[-2];
```

### Implemented System Calls

| SVC Number | Macro | Action |
|---:|---|---|
| `0` | `SVC_PENDSV` | Pends PendSV (`SCB->ICSR |= 1U << 28`) during mutex contention |
| `1` | `SVC_TASK_YIELD` | Blocks the current task, initializes its sleep countdown, moves its node to `wait_list`, and pends PendSV |
| `2` | `SVC_DMA_USART` | Enqueues a string into the DMA transmission circular ring buffer |
| `3` | `SVC_TASK_PAL` | Restores Privileged Thread mode (`CONTROL = 0x02`) |

---

## 7. PendSV Context-Switching Engine and Scheduler

`PendSV_Handler` is implemented as a naked exception handler and configured at the lowest exception priority (`0xFF`).

This ensures context switching is deferred until higher-priority exceptions and interrupts have completed.

### Context-Switching Sequence

**1. Save the outgoing task context**

- Read PSP using `MRS R0, PSP`.
- Save `R4–R11` using `STMDB R0!, {R4-R11}`.
- Store the updated PSP in `current_tcb->psp_value`.

**2. Schedule the next task**

Call `schedule_next_task()` while preserving `R12` and LR.

The function uses `CPSID I` and `CPSIE I` to protect scheduler operations.

Scheduling logic:

- If `current_tcb != &idle_task` and the current task is `TASK_READY`, rotate its node from the front of `ready_list` to the back.
- If `ready_list` is empty, select `idle_task`.
- Otherwise, select the task represented by `container_of(ready_list.next, TCB_t, node)`.

**3. Restore the incoming task context**

- Restore `R12` and LR.
- Load the selected task's saved PSP.
- Restore `R4–R11` using `LDMIA R0!, {R4-R11}`.
- Update PSP using `MSR PSP, R0`.
- Return using `BX LR`.

The Cortex-M3 hardware automatically restores the remaining eight-word exception frame during exception return.

---

## 8. Atomic Synchronization

Shared access to the serial printing resource is coordinated through:

- `mutex_acquire()`
- `mutex_release()`

### Hardware Exclusive Access

The mutex implementation uses the ARMv7-M exclusive access mechanism:

- `LDREX` reads the lock while establishing an exclusive monitor.
- `STREXEQ` conditionally attempts to acquire the lock when its value is zero.
- `IT EQ` controls conditional execution of the exclusive store.
- GCC early-clobber (`=&r`) constraints prevent input/output register aliasing.
- `"cc"` and `"memory"` clobbers prevent unsafe compiler reordering.
- `DMB` barriers enforce memory ordering during acquisition and release.

### Cooperative Yield During Contention

When a task cannot acquire the mutex:

1. It invokes `SVC #0x00` (`SVC_PENDSV`).
2. The kernel pends PendSV.
3. The task remains in `TASK_READY` state.
4. The scheduler rotates the task through the ready queue.

This allows other ready tasks to execute without blocking the entire system.

---

## 9. Preemptive Timekeeping with SysTick

SysTick is configured for a 1 ms periodic interrupt using the 8 MHz system clock.

```c
SysTick->LOAD = 8000 - 1;
```

### Task Wake-Up Mechanism

`SysTick_Handler` traverses only `wait_list`, using safe forward caching:

```c
next = curr->next;
```

This preserves the next node before unlinking the current one.

For every waiting task:

1. Decrement `ticks_to_wait`.
2. Check whether `ticks_to_wait == 0`.
3. If the countdown expires, set the task state to `TASK_READY`.
4. Remove its node from `wait_list`.
5. Insert it at the back of `ready_list`.

After traversing the entire waiting queue, PendSV is requested if one or more tasks have become ready.

This ensures all tasks whose sleep countdowns expire on the same tick are processed before the context switch.

### Exception Priority Architecture

| Exception / IRQ | Priority | Purpose |
|---|---:|---|
| SysTick | `0x80` | Periodic timekeeping and task wake-up |
| SVC | `0x80` | System call dispatch |
| DMA1 Channel 7 | `0x80` | DMA transmission completion |
| PendSV | `0xFF` | Deferred context switching |

Equal priority among SysTick, SVC, and DMA1 Channel 7 prevents these handlers from preempting one another during kernel queue and ring-buffer updates.

PendSV has the lowest priority to ensure context switching occurs after higher-priority exception processing.

---

## 10. Asynchronous USART2 Transmission via DMA

To avoid stalling the CPU inside `SVC_Handler` while polling `USART2->SR` for the TXE flag, serial transmission is decoupled through:

- A 256-byte circular ring buffer: `transmit_buffer[256]`.
- DMA1 Channel 7 configured for USART2 TX.
- An interrupt-driven transmission completion mechanism.

### Producer: Enqueuing Serial Data

`usart2_dma_print()` is invoked through `SVC #0x02`.

The producer:

1. Temporarily disables interrupts using `CPSID I`.
2. Copies characters into `transmit_buffer[tx_head]`.
3. Uses power-of-two masking for circular indexing:

```c
next_head_pos = (tx_head + 1U) & (TX_BUFFER_SIZE - 1U);
```

4. Checks for a full buffer using `next_head_pos == tx_tail`.
5. If DMA is idle (`!dma_busy`), calls `dma_kick_tx()` to initiate transmission.
6. Restores interrupts using `CPSIE I`.

### DMA Configuration

DMA1 Channel 7 is configured with:

| Register / Setting | Configuration |
|---|---|
| USART2 CR3 | `DMAT = 1` |
| CPAR | Address of `USART2->DR` |
| CMAR | Address of `transmit_buffer[tx_tail]` |
| MINC | `1` (Memory increment enabled) |
| DIR | `1` (Memory-to-peripheral) |
| TCIE | `1` (Transfer complete interrupt enabled) |
| PSIZE / MSIZE | 8-bit |

### Consumer: DMA Transfer Completion

`DMA1_Channel7_IRQHandler()` handles completed DMA transfers.

On the TCIF7 flag (`DMA1->ISR`, bit 25):

1. Clear the transfer-complete flag.
2. Disable DMA1 Channel 7.
3. Advance the tail pointer:

```c
tx_tail = (tx_tail + dma_tx_len) & (TX_BUFFER_SIZE - 1U);
```

4. If `tx_tail != tx_head`, immediately initiate the next contiguous DMA transfer.
5. Otherwise, clear `dma_busy = 0`.

This mechanism handles circular-buffer wrap-around by transmitting contiguous chunks sequentially, without requiring CPU-driven character-by-character transmission.

---

## 11. Hardware Verification

The RTOS has been tested on the **STM32 NUCLEO-F103RB** development board using the ST-Link Virtual COM Port.

### Serial Configuration

| Parameter | Value |
|---|---|
| Interface | USART2 |
| Baud rate | 115200 |
| Data bits | 8 |
| Parity | None |
| Stop bits | 1 |
| Terminal | PuTTY |

### Task Execution Verification

Four user tasks were verified executing at their configured sleep intervals:

| Task | Sleep Interval |
|---|---:|
| Task 0 | 500 ms |
| Task 1 | 750 ms |
| Task 2 | 1000 ms |
| Task 3 | 1250 ms |

### PuTTY Serial Output

The following output demonstrates the execution of all four tasks:

```text
THIS IS TASK 0
THIS IS TASK 1
THIS IS TASK 2
THIS IS TASK 3
THIS IS TASK 0
THIS IS TASK 1
THIS IS TASK 0
THIS IS TASK 2
THIS IS TASK 3
```

### Hardware Demonstration

https://github.com/Ashesh-1792/Cortex-M3-MicroRTOS/blob/main/PuTTY_Output.png

*Serial output captured from the STM32F103RB running the RTOS.*

---

## Project Repository

**Repository:** [Cortex-M3-MicroRTOS](https://github.com/Ashesh-1792/Cortex-M3-MicroRTOS)

