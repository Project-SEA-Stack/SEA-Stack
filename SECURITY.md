# Security policy

## Supported versions

Security fixes are made on the `dev` branch and included in the next release.
Earlier releases are not patched.

## Reporting a vulnerability

Please do not report security problems in public issues or discussions.

Use GitHub's private reporting instead: on the repository's
[Security tab](https://github.com/Project-SEA-Stack/SEA-Stack/security), choose
**Report a vulnerability**. The report is visible only to the maintainers.

Include, as far as you can:

- the SEA-Stack version or commit, and the platform;
- what an attacker could do, and under which conditions;
- steps or input files that reproduce the problem.

The maintainers will acknowledge the report and keep you informed while it is
assessed and fixed.

## Scope

SEA-Stack is simulation software that runs locally on input files chosen by its
user. Reports of particular interest concern input files (YAML, HDF5, mesh and
wave-elevation files) that make `run_seastack` or the bundled Python tools
execute code or write outside the case directory, and problems in the release
packages or the build and release scripts.

Wrong numerical results are not security problems; please report them as
ordinary [issues](https://github.com/Project-SEA-Stack/SEA-Stack/issues).
