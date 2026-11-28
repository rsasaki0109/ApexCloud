# Development rules

- C++20, namespace apexcloud, MIT source; Eigen is the only required external library.
- Implement algorithms independently. Preserve license notices if adding third-party code.
- Read docs/architecture.md and docs/research.md before changing data contracts.
- Keep all public headers self-contained. No ROS/PCL/Boost/FLANN dependency in core.
- Validate counts, nonfinite parameters, integer conversions and degenerate geometry.
- Coordinate matrices are 3xN; every attribute has N columns. Selections preserve attributes.
- Report unsupported formats and degeneracy explicitly; no placeholder success paths.
- Add independent analytical/property tests for numerical algorithms. Do not rely on assert
  in Release test binaries. Run CTest and ASan/UBSan after meaningful algorithm changes.
- Benchmarks must consume output, validate it and record environment, warmups and repeats.
- Never claim a speedup without measured like-for-like evidence. Shared CI timings are
  artifacts, not hard regression gates. Optional competitor dependencies stay in benchmarks.
- Independent work may be delegated with explicit file ownership and shared API agreement.
