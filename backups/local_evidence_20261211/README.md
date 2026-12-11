# Local-only complete archive; manifest retained remotely

The full archive and numbered parts are retained on this workstation only, per the user request to reduce remote data volume. Earlier experiments are summarized in docs/HANDOFF_AND_CONTAINER_CLEANUP_20261211.md. Recent key real-robot records are published under results/key_chirp_20261211/.

# Local evidence archive

Concatenate numbered parts in order to reconstruct local_evidence.tar.gz; verify SHA-256 in manifest.json before extraction into a new empty directory. All archived regular files were independently verified against their source hashes. Original expanded files remain local; only manifests and this index are committed.
