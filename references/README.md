# References

`docs/SPEC_MANIFEST.md` is the tracked index of the 28 vendor and standards
documents used for bringup. The PDF bytes are not committed.

`python3 tools/fetch_specs.py` downloads them into this directory and writes
`references/manifest.json`. Both are gitignored. Design notes under
`docs/design/` cite the manuals (for example RM0090 and UG585).
