# Algorithm

Not yet. Planned:

- `baseline.py`: B0 (no filter) and B1 (2nd-order Butterworth low-pass), exactly as defined in [docs/interface.md §5](../../docs/interface.md).
- The team algorithm.
- `run.py`: reads data as in §2, writes output as in §3 to `submissions/<team>/`.

Algorithms must be causal and read only the permitted keys (interface §4).
