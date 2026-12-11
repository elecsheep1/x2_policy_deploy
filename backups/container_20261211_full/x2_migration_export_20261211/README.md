# Local-only complete archive; manifest retained remotely

The full archive and numbered parts are retained on this workstation only, per the user request to reduce remote data volume. Earlier experiments are summarized in docs/HANDOFF_AND_CONTAINER_CLEANUP_20261211.md. Recent key real-robot records are published under results/key_chirp_20261211/.

# Verified container migration

Raw content: 3125283593 bytes. Join container_custom.tar.gz.part* in numeric order; verify archive SHA-256 against manifest.json, then extract into a new empty directory. Manifest includes original custom source, data, logs, build/install and configuration. verification.json records an independent hash check of every regular member.

Unsegmented archive, expanded files and private_tokens.json are local-only; ephemeral IPC credentials are excluded from published parts. Build/install symlinks are preserved in the archive and deliberately not materialized in expanded/. Official SDK and system files were not included or changed.
