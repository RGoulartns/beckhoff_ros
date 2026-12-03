# Beckhoff ADS library

The ADS client library from https://github.com/Beckhoff/ADS, commit
24e598a113edfdc0d34414bfefb847930d94cb87 (version 113.0.36-1), under the MIT
license (LICENSE). Only the files that `cmake/BeckhoffAds.cmake` compiles and
their headers are included, unmodified, so the library builds without
internet access.

To update, copy the same files from a newer checkout and update the commit
above (a newer version may need more files: the compiler names any missing
header):

```sh
git clone https://github.com/Beckhoff/ADS.git /tmp/ADS
cd third_party/ADS
find AdsLib -type f | while read -r f; do cp "/tmp/ADS/$f" "$f"; done
cp /tmp/ADS/LICENSE .
```

To try another version without copying, configure with
`-DBECKHOFF_PLC_ADS_SOURCE_DIR=/path/to/ADS`.
