# Telemetry timing in 5.8

Case 59 stopped during airborne review in the [5.7 flight study](RESULTS57.md). At a displayed 20.00 ms the application had read one packet and completed one review, which a newer reading had superseded. There was no detailed arrival trace for that particular attempt.

## What we reproduced

A 5 ms simulator tick can land exactly on the inclusive deadline. Subtracting two floating-point timestamps can turn that into an apparent overrun. For example, Python evaluates `44.020 - 44.000` as `0.020000000000003126`. In the [in-memory race](deadline58.py) the first packet was queued at the start. Reading, decoding and reviewing used 5, 10 and 5 ms respectively. The second packet appeared at 20 ms, and the next checks took place within the same simulator tick.

The frozen [5.7 B code](https://github.com/hyvvs/RaptorBench/commit/34f3903b138fe2d8b01645b49c6a7ecc7c10a9ec) reproduced the original message and counters exactly. Under 5.8, the [review](../app/flight_input.py) compares timestamps in integer nanoseconds. Both packets are decoded and the second review sees the new 16 m/s test reading. This confirms a potential failure mechanism. The historic record cannot distinguish that mechanism from a real overrun rounded to the same display value.

The maximum remains eight attempts sharing 20 ms in the air or 100 ms before launch. The final successful review must still match the latest packet generation and have no data waiting. If a read has already consumed the budget and exceeded it, no new review begins. A reversed clock stops the session. A transient invalid packet still prevents approval even if followed by a valid one in the same read. A superseded check is repeated before dispatch. A transmitted command is never repeated because of these changes.

## Reproduce the checks

These commands run offline from the repository root. No serial device, PX4 process or aircraft is needed.

```bash
python3 sitl/deadline58.py --tick
python3 sitl/deadline58.py | diff -u sitl/deadline58.json -
python3 -m unittest discover -s sitl -p test_deadline58.py
(cd app && python3 -m unittest test_flight_input test_runway_session test_survey_link test_watchdog58)
```

To compare with 5.7, copy only the replay script into the sitl directory of a separate checkout and use `--tick` there. The ten [recorded exercises](deadline58.json) include the clock example, a review immediately before, at and one nanosecond after the deadline, read and decoder delays, constantly changing telemetry, a transient high airspeed, excessive backlog and a reversed clock. Three reviews succeed and seven refuse for the expected reason. The fixture verifies that no flight commands were written.

## Reading timing evidence

Use `python3 sitl/deadline58.py --trace /path/to/sortie.jsonl` to audit the sent guidance rows from a new flight. Each successful request includes a `health.settle` snapshot from its last telemetry check. A timeout instead reports counts and phase times in the error. Only read batches during this review are measured. Missing logs cannot establish timely transmission.

| Field | Measurement |
| --- | --- |
| elapsed_ns, budget_ns | Total review window and permitted interval, in nanoseconds |
| read_ns | Time querying queued bytes and reading from the serial or simulated transport |
| decode_ns | Decoder time including packet callbacks |
| review_ns | Flight-state checks, excluding measured read and decode intervals inside those checks |
| peak_bytes | Largest reported receive backlog immediately before a measured read |
| arrivals | First 32 read batches with completion offset in nanoseconds, bytes waiting, bytes read and messages decoded |
| reads, packets | Total read batches and accepted packet count, including batches beyond the first 32 |
| drains, reviews, superseded | Queue drains, completed or attempted reviews and reviews invalidated by fresher data |

Read completion is the earliest recorded receipt for a batch. The port supplies no individual wire arrival timestamps. The observation does not measure pre-existing queue residence or transport latency. The balance of elapsed time includes scheduling, guard checks and decoded packet bookkeeping. A zero interval during a simulated flight can mean that execution stayed within one clock tick. The logged times do not establish companion CPU performance or the time at which PX4 acted on a command.
