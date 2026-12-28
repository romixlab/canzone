# Time-triggered CAN on FDCAN1 of the STM32H7

In time-triggered CAN (TTCAN, ISO 11898-4), every node sends at fixed times instead of whenever it has a frame. One node, the *time master*, sends a *reference message* that starts each *basic cycle*. The cycle is divided into *time windows*, and an *exclusive window* belongs to a single frame of a single node. No frame has to wait for another one, so the time each frame arrives at is known in advance.

FDCAN1 of the STM32H7 can keep such a schedule in hardware. The feature `ttcan` drives it, and is experimental: the module `canzone::ttcan` changes without notice, and covers only a node that is the sole time master.

This page collects what the manual says about five questions that decide where the hardware is useful. The chapters are those of RM0468 Rev 3 (STM32H72x and H73x), and the errata are those of ES0491 Rev 9. The last chapter has the measurements.

## CAN FD and the reference message

The hardware supports CAN FD in a time-triggered network: "The CAN FD option can be used together with event-triggered and time-triggered CAN communication" (61.1). Timestamps of CAN FD frames need the external counter TIM3 (61.5.8).

The reference message is a data frame with an identifier of its own (61.4.7). The three lowest bits of the identifier are the priority of the time master, and all higher bits mark the frame as a reference message. Its first data bytes come from the hardware:

| Byte | Level 1 | Level 2 |
|---|---|---|
| 1 | `Next_is_Gap`, one reserved bit, and the cycle count in 6 bits | The same as in level 1 |
| 2 | – | Fraction of the reference mark in 7 bits, and the discontinuity bit |
| 3 | – | Reference mark of the time master, low byte |
| 4 | – | Reference mark of the time master, high byte |

The manual numbers the bits of these bytes from 0 to 7 in the order of the table (Tables 508 and 509), without saying which one is the most significant. The application can add data up to a total of eight bytes, which the hardware takes from TX buffer 0 (61.4.14, 61.6.2).

The manual does not say whether the reference message itself can be a CAN FD frame. In the test below it was a classic frame, in a network whose other frames were CAN FD frames with bit rate switching. The register that selects its additional data (61.6.2) does not mention the format bit or bit rate switching.

## The time unit

All times of the schedule are counted in *network time units* (NTU, 61.4.8). The length of a unit depends on the level of the network:

- In level 1, a unit is one nominal bit time. That is 1 µs at 1 Mbit/s.
- In level 2, a unit is the period of the CAN clock multiplied by a ratio of two integers. With a clock of 64 MHz and a ratio of 64, a unit is 1 µs.

The numerator of the ratio is between 0x10000 and 0x1FFFF, and the denominator between 1 and 0x3FFF. In level 2 the ratio is at least 8 (61.6.5). The time within a cycle has 16 bits, so a cycle has at most 65,535 units.

## When the hardware starts a frame

The time of the cycle counts from the sample point of the start-of-frame bit of the reference message (61.4.9). The hardware starts a frame when this time reaches the time mark of its trigger, never earlier.

If the bus is busy at that moment, the frame can still start late, but only within the *TX enable window*. This window is 1 to 16 units long and begins with the time window (61.6.4). A frame that cannot start in it is not sent in that time window at all (61.4.9). With a unit of 1 µs, a frame therefore starts at most about 16 µs late.

For the reference message, the hardware reacts to the request at the next sample point. The length of a basic cycle is the time mark of the reference message plus one unit plus one bit time (61.4.9). The manual gives no such delay for the other frames.

## Automatic retransmission

Automatic retransmission does not have to be off. The bit `DAR` in `FDCAN_CCCR` is offered as an option for time-triggered communication (61.4.1), and the chapters about TTCAN do not require it. A frame that fails in an exclusive window is not repeated at once: it waits for the next time its trigger becomes active (61.4.14). The reference message is different, it is repeated immediately after an error (61.4.7).

An erratum speaks for leaving automatic retransmission on. With `DAR` set, a transmission can fail after arbitration is lost at one of the first two identifier bits (ES0491, 2.22.3). The other two FDCAN errata do not matter here:

- Edge filtering can desynchronize the receiver (2.22.1). It is off by default.
- Frames of the TX FIFO can be sent in the wrong order next to dedicated TX buffers (2.22.2). There is no TX FIFO in time-triggered operation (61.4.14).

A node without TTCAN hardware needs `DAR`, or another way to stop repetitions, because its controller would otherwise repeat a failed frame outside its window.

## A node without TTCAN hardware

Such a node sees ordinary CAN frames, and can take part as a time slave if its software does the timing.

It can do the following:

- Recognize the reference message by its identifier, and take the start of the cycle from the receive timestamp.
- Send its own frame a fixed time later. The time between the request and the start of the frame depends on its software and its controller, so its window must be wider than that of a hardware node.
- Acknowledge and receive all frames. The time master needs this: without an acknowledge it repeats the reference message and the schedule does not start (61.4.9).

It cannot do the following:

- Replace the time master when that one fails.
- Rely on its controller to keep it out of the windows of others. A late frame that covers the TX enable window of a hardware node suppresses the frame of that node. Every such failure raises a counter of the trigger, and at 7 the hardware node stops all frames except the reference message (61.4.13, 61.4.14).
- Rely on its controller to notice a missing reference message. The software must stop sending by itself when the last one is too old.
- Use the global time of the network, or correct the drift of its clock, without calculating both in software.

A hardware node can supervise it. An `Rx_Trigger` checks whether the expected frame has arrived by a given time (61.4.9). The module `ttcan` does not offer this trigger.

## Stopping and starting

In strictly time-triggered operation, the time master cannot leave out single reference messages, because it can announce a gap only in the event-synchronized mode (61.4.10). It stops when it enters configuration mode. After the start, the first reference message begins the synchronization, and the second one enables all other frames (61.4.9).

When reference messages are missing, the watch trigger stops all bus traffic of a hardware node, including acknowledges. The node stays silent until its software stops and starts it (61.4.13).

## Ordinary frames

A TX FIFO or TX queue is not available in levels 1 and 2 (61.4.14). Each frame waits in a dedicated TX buffer for a time window that belongs to this buffer. A frame that must go out at once, such as an emergency stop, therefore waits for its next window. A bus that also carries such frames is better off with a schedule in software.

## Measured

`hil/run-bus.sh ttcan` was run once, on 29 Dec 2026. The STM32H725 led the network in level 2 with cycles of 5 ms, and an STM32G0B1 without TTCAN hardware followed. Its software polled the timestamp counter. Each node sent one frame per cycle, at 1 Mbit/s with bit rate switching, and nothing else was on the bus. All times are in steps of 1 µs, as received by the other node.

| What | Result in 12,000 cycles |
|---|---|
| Reference message to reference message | 4999 to 5001 µs |
| Frame of the STM32H725, time mark 1000 | 1001 to 1002 µs after the reference message |
| Frame of the STM32G0B1 | 2633 to 2644 µs after the reference message |
| Missed or extra frames | 0 |

The STM32H725 was then stopped five times for 100 ms. The STM32G0B1 sent nothing meanwhile, and sent again in the first cycle after each stop. The STM32H725 sent its own frame again in the second cycle, about 11 ms after its start.
