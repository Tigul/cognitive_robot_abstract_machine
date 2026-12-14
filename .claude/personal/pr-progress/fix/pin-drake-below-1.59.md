## fix/pin-drake-below-1.59 — cram2 PR #1197 (label bug-fix; now marked ready, not by me)
Plan: pin `drake<1.59` in semantic_digital_twin's `iris` extra; drake 1.59 logs with
lineno=None, which breaks pytest log capture in test_gcs_polygons.py (path_from_to).
Done (2026-12-14): pin committed; CI still got 1.59 because scripts/install_dependencies.sh ran
`uv pip install drake` unpinned -> now installs `-r semantic_digital_twin/pyproject.toml --extra iris
--no-sources`; cramployer test_shared_installation.py updated (8 passed). PR description updated.
Next: check CI of #1197 (krrood_probabilistic_models job fails there too — fixed separately in #1199).
Lift the pin once drake fixes lineno (no upstream drake issue filed yet).
