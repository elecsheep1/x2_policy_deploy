# Container custom workspace snapshot

Concatenate parts in numeric order to reconstruct `container_custom_full.tar.gz`, then verify SHA-256 from manifest.json. The unsegmented local file is not committed; all parts are committed. Archive includes the full custom workspace, raw data, build/install/log, custom backups and temporary UDP profile. Does not include official SDK or system files. Container and local source differences are preserved, not overwritten.

```bash
cat container_custom_full.tar.gz.part* > /tmp/container_custom_full.tar.gz
sha256sum /tmp/container_custom_full.tar.gz
tar -tzf /tmp/container_custom_full.tar.gz
```

Extract for inspection into a new directory, never directly over `/` or the official SDK.
