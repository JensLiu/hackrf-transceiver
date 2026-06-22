# Token-Ring SDR Integration

This code path is intended for an SDR-to-SDR token-ring design where the MAC layer already guarantees safe delivery and ordering.

## What is tested

The harness in `sdr_buffer_fill_test.c` exercises the SDR-side control logic without any hardware attached:

- `OP_POLL` transitions the FSM from `SDR_PENDING` to `SDR_ACTIVE`.
- Repeated `OP_DATA` packets fill the SDR TX queue.
- When the queued payload reaches `TX_HIGH_WATER`, the FSM emits `OP_PAUSE`.

This validates queueing and backpressure logic only. It does not test radio transport, timing, or a second SDR.

The companion harness in `sdr_drain_resume_test.c` extends that check by:

- Filling the queue until `OP_PAUSE` is emitted.
- Injecting a synthetic `OP_GRANT` from the ring side.
- Verifying queued `OP_DATA` packets drain FIFO order.
- Verifying `OP_RESUME` is emitted after the drain.

## How to run hubless

The FSM in `FPGA_SDR_ctrl_protocol.c` can run without a hub callback:

- Set `sdr_fsm_ops_t.send_to_hub = NULL`.
- Keep `send_to_fpga` implemented so the SDR can still reply with `OP_READY`, `OP_PAUSE`, and `OP_RESUME`.
- Feed incoming FPGA packets into `sdr_fsm_handle_fpga_pkt()`.
- Ignore hub packets by not wiring any hub-side receive path.

## Token-ring flow

In a token-ring MAC, the SDR buffer is only the staging area before the packet is forwarded to the next SDR:

1. The FPGA sends sample data as `OP_DATA`.
2. The SDR queues the data locally.
3. The token-ring MAC forwards the queued data to the next SDR.
4. The receiver applies its own flow control and delivery checks.

Because the ring already arbitrates access, the old `REQ_SLOT` / `GRANT` / `DONE` hub exchange is optional for this path.

## Practical checklist

- Keep FIFO ordering in the SDR queue.
- Preserve `OP_PAUSE` / `OP_RESUME` to protect the FPGA side from overflow.
- Keep payload lengths within `MAX_PAYLOAD_BYTES`.
- Verify the transport framing separately from the FSM.

## Reference files

- `protocol.h` defines the wire format and opcodes.
- `FPGA_SDR_ctrl_protocol.c` implements the queueing and backpressure FSM.
- `sdr_buffer_fill_test.c` is the no-hardware test harness.