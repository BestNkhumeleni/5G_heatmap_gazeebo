#!/usr/bin/env bash
# Download the Vienna 4G/5G Drive-Test Dataset (TU Wien) from Zenodo and check the MD5 sums.
#
#   validation/vienna/fetch_dataset.sh [out_dir]          (default data/zenodo)
#
# Record 21372657 = version 5 (the version described in the Scientific Data article).
# Concept DOI (all versions): 10.5281/zenodo.18322065. Licence CC BY 4.0.
# Override the record with ZENODO_RECORD=<id>.
set -euo pipefail

OUT="${1:-data/zenodo}"
RECORD="${ZENODO_RECORD:-21372657}"
mkdir -p "$OUT"

curl -sSfL --retry 5 --retry-delay 5 "https://zenodo.org/api/records/$RECORD" -o "$OUT/record.json"
python3 - "$OUT/record.json" > "$OUT/files.tsv" <<'EOF'
import json, sys
r = json.load(open(sys.argv[1]))
m = r.get("metadata", {})
lic = (m.get("license") or {}).get("id") if isinstance(m.get("license"), dict) else m.get("license")
print(f"# {m.get('title')} | version {m.get('version')} | doi {r.get('doi')} | "
      f"published {m.get('publication_date')} | license {lic}", file=sys.stderr)
for f in r.get("files", []):
    url = f.get("links", {}).get("self") or f.get("links", {}).get("download")
    print(f["key"], f["size"], f.get("checksum", ""), url, sep="\t")
EOF
echo "Files in Zenodo record $RECORD:"
cat "$OUT/files.tsv"

while IFS=$'\t' read -r key size checksum url; do
    dest="$OUT/$key"
    if [ -f "$dest" ] && [ "$(stat -c %s "$dest")" = "$size" ]; then
        echo "cached: $key"
    else
        echo "downloading: $key ($size bytes)"
        curl -sSfL --retry 5 --retry-delay 10 -o "$dest" "$url"
    fi
    if [ "${checksum%%:*}" = "md5" ]; then
        got=$(md5sum "$dest" | cut -d' ' -f1)
        if [ "$got" != "${checksum#md5:}" ]; then
            echo "MD5 mismatch for $key: got $got, expected ${checksum#md5:}"
            rm -f "$dest"
            exit 1
        fi
        echo "md5 ok: $key"
    fi
done < "$OUT/files.tsv"
