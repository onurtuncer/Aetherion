# Versioned interfaces

Machine-readable contracts between Aetherion and other repositories. Each file
is one version of one interface, `<name>_v<version>.json`.

* **A published version never changes.** Its SHA-256 is in `SHA256SUMS`, and
  CI fails if the file no longer matches. To change an interface, add
  `_v<n+1>.json` and keep the old file for as long as it is supported.
* **Consumers pin both** the version number and the SHA-256. Hemerion does so
  in `cmake/aetherion_interfaces.cmake`.
* **Aetherion names no consumer.** The lock works in one direction only
  (ADR-0001).

A version counts as published once it is on `main`.
