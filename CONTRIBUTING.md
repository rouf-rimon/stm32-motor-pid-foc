# Contributing

Thanks for your interest. This is a portfolio / learning project; issues and small, focused pull requests are welcome.

## Before you start

- Search existing issues first, and open an issue for larger changes so the approach can be agreed.
- Keep claims honest: distinguish simulated, host-tested and hardware-measured results. Do not present simulation output as bench data.
- Never commit secrets, tokens or personal data. Treat motor power stages as hazardous: state voltage/current limits in any hardware report.

## Local checks

```bash
gcc -Wall -Wextra -I firmware/include tests/test_pid.c -o /tmp/test_pid && /tmp/test_pid
```

CI runs the same host test on every push and pull request. Firmware / hardware changes should state clearly what was and was not tested on real hardware.

## Pull requests

1. Fork the repository and create a branch from `main`.
2. Make one logical change per pull request, with tests where practical.
3. Update the README / docs if behaviour, wiring or results change.
4. Describe the change, the test command you ran and its result in the PR description.

## Licence

By contributing, you agree that your contribution is licensed under the MIT Licence (see `LICENSE`).
