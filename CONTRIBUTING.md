# Contributing

The coding rules are in [docs/CODING_STANDARD.md](docs/CODING_STANDARD.md).

```bash
./tools/build.sh format
./tools/build.sh debug
./tools/build.sh arm
./tools/build.sh examples
```

`./tools/build.sh` uses a compiler already on `PATH` and falls back to Nix when that compiler is missing. Nix is not required to consume an installed package.

Commit subjects:

- `feat(scope):`
- `fix(scope):`
- `docs(scope):`
- `test(scope):`
- `refactor(scope):`
- `build(scope):`
- `ci(scope):`
- `chore(scope):`

`./tools/release.sh package` writes local archives under `dist/`. It does not create a tag or a GitHub Release.
