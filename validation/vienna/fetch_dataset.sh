#!/usr/bin/env bash
# Download the Vienna 4G/5G Drive-Test Dataset (TU Wien) from Zenodo and check the MD5 sums.
#
#   validation/vienna/fetch_dataset.sh [out_dir]          (default data/zenodo)
#
# Record 21372657 = version 5 (the version described in the Scientific Data article).
# Concept DOI (all versions): 10.5281/zenodo.18322065. Licence CC BY 4.0.
# Override the record with ZENODO_RECORD=<id>, or skip Zenodo entirely with
# VIENNA_DATASET_URL=<url of the dataset zip> (e.g. a release asset of this repository).
set -euo pipefail

OUT="${1:-data/zenodo}"
RECORD="${ZENODO_RECORD:-21372657}"
UA="gazebo-5g-validation/1.0 (+https://github.com/BestNkhumeleni/5G_heatmap_gazeebo)"
mkdir -p "$OUT"

# get <url> <dest>: one request (curl retries only transient errors); prints the reply on failure
get() {
    local code
    code=$(curl -sSL --retry 3 --retry-delay 10 -A "$UA" -o "$2" -w "%{http_code}" "$1" || true)
    if [ "$code" != "200" ]; then
        echo "HTTP $code for $1"
        head -c 600 "$2" 2>/dev/null | tr -d '\r' | sed 's/^/  | /'; echo
        return 1
    fi
}

if [ -n "${VIENNA_DATASET_URL:-}" ]; then
    name=$(basename "${VIENNA_DATASET_URL%%\?*}")
    [ -s "$OUT/$name" ] || get "$VIENNA_DATASET_URL" "$OUT/$name"
    ls -l "$OUT/$name"
    exit 0
fi

if ! get "https://zenodo.org/api/records/$RECORD" "$OUT/record.json"; then
    echo "Could not read Zenodo record $RECORD from this machine."
    echo "Download the dataset zip from https://doi.org/10.5281/zenodo.$RECORD yourself and either put it"
    echo "in $OUT/ or set VIENNA_DATASET_URL to a copy you host (e.g. a release asset of this repository)."
    exit 1
fi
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
        get "$url" "$dest"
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
