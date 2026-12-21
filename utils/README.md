# IP utilities

Run all commands from the `utils/` directory.

## Linting and Simulation

### Prerequisites

Tested with the following versions.

- GNU Make 4.3
- Verilator 5.052
- Python 3.10.12
- cocotb 2.0.1

### Usage

```bash
make <lint|test> <ip> [component]
```

Supported IPs are `i2s`, `uart` and `fifo`.

### Linting

```bash
make lint i2s             # Lint the whole IP
make lint i2s i2s_clkgen  # Lint an individual component
```

### Simulation

```bash
make test i2s             # Run all test suites for the IP
make test i2s i2s_rx      # Run one test suite
make -k test i2s          # Continue with other suites after a failure
```

## Physical Design

### Prerequisites

- GNU Make and Docker running on Linux or WSL2
- [OpenROAD Flow Scripts](https://github.com/The-OpenROAD-Project/OpenROAD-flow-scripts) via Docker

The separate `Makefile.syn` pins the ORFS image by digest. Docker downloads it automatically on first use.

### Usage

```bash
make -f Makefile.syn <ip> [stage]
```

```bash
make -f Makefile.syn i2s         # Full flow
make -f Makefile.syn i2s synth   # Logic synthesis only
make -f Makefile.syn i2s drc     # Separate design rule check
make -f Makefile.syn uart        # Requires UART synthesis files
make -f Makefile.syn fifo        # Requires FIFO synthesis files
make -f Makefile.syn clean       # Remove all the builds
```

Stages are `all` (default), `synth`, `floorplan`, `place`, `cts`, `route`, `finish` and `drc`.

