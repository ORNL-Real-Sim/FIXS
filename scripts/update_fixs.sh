#!/usr/bin/env bash
# ============================================================================
#  Fetch/refresh a FIXS build into a consuming application's checkout (POSIX).
#
#  NOT a user entry point - the application's front door owns that
#  (./run_cosim.sh --update-fixs). That front door downloads this script from a
#  FIXS release tag and runs it; if the user then picks a different release, this
#  script hands off to THAT release's copy of itself, so the unpacker always
#  matches the bundle it unpacks. Keeping it here rather than in each app repo is
#  #272: release-format knowledge (zip layout, where the native runtime comes
#  from, the freshness rule) is engine knowledge, and a per-app copy drifts.
#  scripts/update_fixs.ps1 is the exact counterpart; change them together.
#
#  Usage:
#    update_fixs.sh --root /path/to/app                    # pick interactively
#    update_fixs.sh --root /path/to/app --version v0.9.0   # a specific release
#    update_fixs.sh --root . --repo my-fork/FIXS
#    update_fixs.sh --root /tmp/t --zip ./fixs-build-v0.9.1-alpha-linux-x86_64.zip --version v0.9.1-alpha
#    update_fixs.sh --list                                 # installable releases, then exit
#
#  --zip installs a build zip already on disk instead of downloading one;
#  release.yml uses it to test the bundle it just packed BEFORE publishing it
#  (#273). Everything after the download runs unchanged.
#
#  Installs into <root>/FIXS. Requires bash, curl, unzip. No git, no GitHub CLI,
#  no auth - FIXS is public.
#
#  Exit codes: 0 = a complete bundle is in place; 1 = nothing usable installed.
# ============================================================================
set -euo pipefail

ROOT=""
VERSION=""
REPO="ORNL-Real-Sim/FIXS"
SELF_REF=""            # the ref this copy came from; enables the hand-off below
DEFAULT_VERSION=""     # the app's preferred channel, offered as the Enter-default
ZIP_FILE=""            # a build zip on disk to install instead of a release asset
LIST_ONLY=0            # print the releases the picker would offer, then exit

while [[ $# -gt 0 ]]; do
    case "$1" in
        --root)            ROOT="$2";            shift 2 ;;
        --version)         VERSION="$2";         shift 2 ;;
        --repo)            REPO="$2";            shift 2 ;;
        --self-ref)        SELF_REF="$2";        shift 2 ;;
        --default-version) DEFAULT_VERSION="$2"; shift 2 ;;
        --zip)             ZIP_FILE="$2";        shift 2 ;;
        --list)            LIST_ONLY=1;          shift   ;;
        *) echo "[ERROR] unknown argument: $1" >&2; exit 1 ;;
    esac
done
[[ -n "$ROOT" || "$LIST_ONLY" == 1 ]] || { echo "[ERROR] --root is required." >&2; exit 1; }
if [[ -n "$ZIP_FILE" ]]; then
    [[ -n "$VERSION" ]] || { echo "[ERROR] --zip needs --version: it is what FIXS_VERSION.txt records." >&2; exit 1; }
    [[ -f "$ZIP_FILE" ]] || { echo "[ERROR] --zip: no such file: $ZIP_FILE" >&2; exit 1; }
    ZIP_FILE="$(cd "$(dirname "$ZIP_FILE")" && pwd)/$(basename "$ZIP_FILE")"
fi

# git is deliberately NOT required. It used to be, for a sparse clone of
# CommonLib/libsumo/bin; #238 deleted that path from git and moved the runtime to
# a release asset, so the clone silently produced an empty tree.
for tool in curl unzip; do
    command -v "$tool" >/dev/null 2>&1 || { echo "[ERROR] '$tool' is required but not on PATH." >&2; exit 1; }
done

if [[ -n "$ROOT" ]]; then
    ROOT="$(cd "$ROOT" && pwd)"
    OUTPUT_DIR="$ROOT/FIXS"
    VERSION_FILE="$OUTPUT_DIR/FIXS_VERSION.txt"
fi
API="https://api.github.com/repos/$REPO"
DEPS_TAG="fixs-native-deps"     # rolling release carrying the packed native runtimes
# GitHub API calls only. With GITHUB_TOKEN set (as in CI) they are authenticated: anonymous
# calls share 60 an hour with everything else leaving the same IP address.
CURL=(curl -sSL -H 'User-Agent: fixs-fetch' -H 'Accept: application/vnd.github+json')
if [[ -n "${GITHUB_TOKEN:-}" ]]; then CURL+=(-H "Authorization: Bearer $GITHUB_TOKEN"); fi

TMP_DIR="$(mktemp -d "${TMPDIR:-/tmp}/fixs-fetch-XXXXXX")"
cleanup() { rm -rf "$TMP_DIR"; }
trap cleanup EXIT

api_get() {  # api_get <url> <file>: on failure, says GitHub's own reason, not a bare status
    local code
    code="$("${CURL[@]}" -o "$2" -w '%{http_code}' "$1")" || return 1
    [[ "$code" == 200 ]] && return 0
    echo "[ERROR] GitHub API returned $code for $1: $(grep -o '"message":[[:space:]]*"[^"]*"' "$2" | head -n1)" >&2
    return 1
}

# --- Which native runtime belongs on this machine ----------------------------
# Detected, not assumed: this script also runs under Git Bash / MSYS on Windows,
# where the Windows asset is the correct one. The tag doubles as the validation
# selector below, so the two can never disagree.
case "$(uname -s)" in
    MINGW*|MSYS*|CYGWIN*) PLATFORM_TAG="windows-x86_64" ;;
    Linux)                PLATFORM_TAG="linux-x86_64"   ;;
    Darwin)               PLATFORM_TAG="macos-x86_64"   ;;
    *)                    PLATFORM_TAG="linux-x86_64"   ;;
esac

json_field() {  # json_field <file> <field> -> first top-level "field":"value"
    grep -o "\"$2\":[[:space:]]*\"[^\"]*\"" "$1" | sed 's/.*"\([^"]*\)"$/\1/' | head -n1
}

# ---------------------------------------------------------------------------
# A release is INSTALLABLE iff it carries a fixs-build-*.zip. That one rule keeps
# the picker honest with no tag list to maintain: it excludes the native-deps
# release, every Binaries-<sha> bundle (there can be arbitrarily many), and old
# tags like v0.6.0/v0.7.0 cut before the build zip existed, which have no assets
# at all. Four of the six tags visible today are unusable; the menu offered all six.
#
# The releases JSON is walked as an ORDERED key stream rather than parsed: within
# each release object GitHub emits tag_name, target_commitish, draft, prerelease
# and published_at before that release's assets, and browser_download_url occurs
# only inside assets - so a new tag_name reliably starts a new record. This avoids
# a jq dependency without hand-rolling a JSON parser.
# ---------------------------------------------------------------------------
installable_releases() {  # -> TAB-separated: tag, sha7, published(date), rolling|pinned
    api_get "$API/releases?per_page=30" "$TMP_DIR/releases.json" && cat "$TMP_DIR/releases.json" \
      | grep -o '"tag_name":[[:space:]]*"[^"]*"\|"target_commitish":[[:space:]]*"[^"]*"\|"draft":[[:space:]]*[a-z]*\|"prerelease":[[:space:]]*[a-z]*\|"published_at":[[:space:]]*"[^"]*"\|"browser_download_url":[[:space:]]*"[^"]*"' \
      | awk -F'"' '
          function flush() {
              if (tag != "" && ok == 1 && draft != "true")
                  printf "%s\t%s\t%s\t%s\n", tag, substr(sha, 1, 7), substr(pub, 1, 10),
                         (pre == "true" ? "rolling" : "pinned")
          }
          /"tag_name"/          { flush(); tag = $4; sha = ""; pub = ""; ok = 0; pre = ""; draft = ""; next }
          /"target_commitish"/  { sha = $4; next }
          /"published_at"/      { pub = $4; next }
          /"draft"/             { draft = ($0 ~ /true/ ? "true" : "false"); next }
          /"prerelease"/        { pre   = ($0 ~ /true/ ? "true" : "false"); next }
          /"browser_download_url"/ { if ($4 ~ /fixs-build-.*\.zip$/) ok = 1; next }
          END { flush() }'
}

select_release() {  # select_release <list> -> chosen tag on stdout, menu on stderr
    # The list arrives as an ARGUMENT, not on stdin. It used to be piped in
    # (`select_release <<< "$LIST"`), which made the prompt below unanswerable: the
    # while-loop drained stdin to build the menu, so `read -r choice` hit EOF at
    # once, came back empty, and every run took the default - the menu printed and
    # the download started in the same breath, with no chance to answer. The
    # caller's `[[ -t 0 ]]` gate proved a terminal was there; the here-string then
    # took it away. Leaving stdin alone is what makes that gate mean something.
    # scripts/update_fixs.ps1 has always passed the list as a parameter
    # (Select-Release $installable); this brings the two halves back into line.
    local list="$1" lines=() i tag kind sha pub choice default
    while IFS= read -r l; do [[ -n "$l" ]] && lines+=("$l"); done <<< "$list"
    [[ ${#lines[@]} -gt 0 ]] || return 1
    # The Enter-default is the CONSUMING APP's channel preference, not ours: an
    # app built against 0.9.0 features wants v0.9.0-alpha even though 'latest' may
    # be newer. It arrives via --default-version (fixs_default_version in the
    # app's fixs_sources.txt) so the choice lives in the app's config rather than
    # being hardcoded in two scripts per app repo, which is where it used to live.
    # Falling back to the first entry means API order, NOT newest - GitHub orders
    # releases by creation, and a rolling tag keeps its original created_at when
    # republished, so the list is not sorted by publish time.
    default="$(cut -f1 <<< "${lines[0]}")"
    if [[ -n "$DEFAULT_VERSION" ]] && cut -f1 <<< "$(printf '%s\n' "${lines[@]}")" | grep -qx "$DEFAULT_VERSION"; then
        default="$DEFAULT_VERSION"
    fi
    # Annotate every entry with what it resolves to. Bare tag names were not
    # enough to tell the rolling channels apart: 'latest' and 'v0.9.0-alpha' look
    # identical in a menu, and 'latest' then unpacks a zip named after the nearest
    # tag (fixs-build-v0.9.0-alpha-1-g65f2970d.zip), which reads as though the
    # wrong release was installed. Commit + date make them distinguishable BEFORE
    # the choice, not inferable from a filename afterwards.
    {
        echo "Available FIXS releases:"
        for i in "${!lines[@]}"; do
            IFS=$'\t' read -r tag sha pub kind <<< "${lines[$i]}"
            printf "   %d) %-18s %-7s  %s  %s\n" "$((i + 1))" "$tag" "$kind" "$sha" "$pub"
        done
        printf "Which release? [1-%d], Enter = %s (default): " "${#lines[@]}" "$default"
    } >&2
    read -r choice
    if [[ "$choice" =~ ^[0-9]+$ ]] && (( choice >= 1 && choice <= ${#lines[@]} )); then
        cut -f1 <<< "${lines[$((choice - 1))]}"
    else
        echo "$default"
    fi
}

sha256_of() {
    if command -v sha256sum >/dev/null 2>&1; then sha256sum "$1" | awk '{print tolower($1)}'
    elif command -v shasum   >/dev/null 2>&1; then shasum -a 256 "$1" | awk '{print tolower($1)}'
    else echo ""; fi
}

get_asset() {  # get_asset <url> <dest> <required 0|1> - download and verify against the .sha256 sidecar
    # <required>=1 says the release LISTS that sidecar, so failing to fetch or
    # check it is fatal (#273). Only a release that lists none - published before
    # #204 added them - is installed unverified, with a warning. A MISMATCH is
    # always fatal: that is a corrupt or tampered download.
    local url="$1" dest="$2" required="$3" expected actual
    curl -fsSL -H 'User-Agent: fixs-fetch' -o "$dest" "$url"
    if expected="$(curl -fsSL "$url.sha256" 2>/dev/null | awk '{print tolower($1); exit}')" && [[ -n "$expected" ]]; then
        actual="$(sha256_of "$dest")"
        if [[ -z "$actual" ]]; then
            if [[ "$required" == 1 ]]; then
                echo "[ERROR] no sha256sum/shasum on PATH to verify $(basename "$url") against its published .sha256." >&2
                exit 1
            fi
            echo "  [warn] no sha256sum/shasum on PATH - proceeding WITHOUT verification." >&2
        elif [[ "$expected" != "$actual" ]]; then
            echo "[ERROR] checksum mismatch for $(basename "$url"): expected $expected, got $actual" >&2
            exit 1
        else
            echo "    checksum OK ($actual)"
        fi
    elif [[ "$required" == 1 ]]; then
        echo "[ERROR] the release lists $(basename "$url").sha256 but it could not be fetched." >&2
        exit 1
    else
        echo "  [warn] the release publishes no $(basename "$url").sha256 (it predates them) - proceeding WITHOUT verification." >&2
    fi
}

lists_sidecar() {  # lists_sidecar <url> <file of listed urls> -> 1 if <url>.sha256 is listed, else 0
    grep -qxF "$1.sha256" "$2" && echo 1 || echo 0
}

# ---------------------------------------------------------------------------
# Resolve the release.
#
# INVARIANT: --version given => never prompt, never hand off. That is what bounds
# the hand-off below to a single step and makes an infinite bounce impossible.
# ---------------------------------------------------------------------------
if [[ "$LIST_ONLY" == 1 ]]; then
    # What the picker offers, without the prompt, so CI can check the filter
    # against the real release list (#273).
    installable_releases | cut -f1
    exit 0
fi

if [[ -z "$VERSION" ]]; then
    LIST="$(installable_releases)"
    [[ -n "$LIST" ]] || { echo "[ERROR] No installable FIXS release at $REPO (none carries a 'fixs-build-*.zip')." >&2; exit 1; }
    if [[ -t 0 ]]; then
        VERSION="$(select_release "$LIST")"
    elif [[ -n "$DEFAULT_VERSION" ]] && cut -f1 <<< "$LIST" | grep -qx "$DEFAULT_VERSION"; then
        VERSION="$DEFAULT_VERSION"
    else
        VERSION="$(head -n1 <<< "$LIST" | cut -f1)"
    fi

    # Hand off to the chosen release's own copy of this script, so the unpacker
    # always matches the bundle it unpacks (#272). Only reachable when the
    # bootstrap told us which ref we came from and the user picked a different
    # one; --version on the child makes it terminal by the invariant above.
    if [[ -n "$SELF_REF" && "$SELF_REF" != "$VERSION" ]]; then
        echo "Switching to $VERSION's own updater (this copy came from $SELF_REF) ..."
        CHILD="$TMP_DIR/update_fixs_$VERSION.sh"
        if curl -fsSL "https://raw.githubusercontent.com/$REPO/$VERSION/scripts/update_fixs.sh" -o "$CHILD"; then
            exec bash "$CHILD" --root "$ROOT" --version "$VERSION" --repo "$REPO"
        fi
        # Not fatal: a release predating this script still has a build zip we know
        # how to unpack, so carry on with the copy already running.
        echo "  $VERSION has no scripts/update_fixs.sh; continuing with this one."
    fi
fi

if [[ -n "$ZIP_FILE" ]]; then
    # A local zip has no release behind it: nothing to resolve, nothing to
    # verify against. Only the fields the rest of the script reads.
    ASSET_NAME="$(basename "$ZIP_FILE")"
    SHA="local"; PUBLISHED_AT="(local zip)"; PRERELEASE="false"
else
    RELEASE_JSON="$TMP_DIR/release.json"
    api_get "$API/releases/tags/$VERSION" "$RELEASE_JSON" \
        || { echo "[ERROR] Could not find FIXS release '$VERSION' at $REPO." >&2; exit 1; }

    # ---------------------------------------------------------------------------
    # Pick ONE build bundle, by the same two rules #306 applied to the native-deps
    # assets -- because the same trap is one level up here. This was
    # 'fixs-build-.*\.zip$ | head -n1', and the moment a release carries both
    #
    #     fixs-build-v0.9.0-alpha-windows-x86_64.zip
    #     fixs-build-v0.9.0-alpha-linux-x86_64.zip
    #
    # that pattern matches both and head -n1 picks whichever GitHub lists first --
    # installing Linux binaries on Windows, or the reverse, with no complaint. The
    # platform is known ($PLATFORM_TAG); use it.
    #
    #   1. Prefer the platform-qualified name, then fall back to the legacy
    #      unqualified one, so releases published before the split still install.
    #   2. Never take the first of several. Two candidates means the release is
    #      ambiguous: say so and stop.
    # ---------------------------------------------------------------------------
    BUILD_URLS=()
    while IFS= read -r _u; do
        [[ -n "$_u" ]] && BUILD_URLS+=("$_u")
    done < <(grep -o '"browser_download_url":[[:space:]]*"[^"]*"' "$RELEASE_JSON" \
             | sed 's/.*"\(https[^"]*\)".*/\1/' | grep -E 'fixs-build-.*\.zip$')
    # Guarded before the loop: expanding an empty array under `set -u` is itself an
    # error on bash < 4.4, and that trace would replace the real diagnosis.
    [[ "${#BUILD_URLS[@]}" -gt 0 ]] \
        || { echo "[ERROR] Release '$VERSION' carries no 'fixs-build-*.zip' and cannot be installed." >&2; exit 1; }

    # Pass 1 takes the platform-qualified name. Pass 2 accepts a legacy unqualified
    # one, but only after excluding every name that carries SOME platform tag --
    # otherwise 'fixs-build-.*\.zip' would match the other platform's bundle and we
    # would be back to picking by luck.
    select_build_asset() {   # uses BUILD_URLS + PLATFORM_TAG, sets ASSET_URL
        local rx u b
        local -a hits
        ASSET_URL=""
        # The legacy fallback is offered to WINDOWS only. Every unqualified bundle
        # ever published was built on Windows and holds .exe files, so accepting one
        # on Linux would install a tree with no runnable binary in it and report
        # success. Windows keeps installing today's releases untouched.
        local -a patterns=("^fixs-build-.*-${PLATFORM_TAG}\.zip$")
        [[ "$PLATFORM_TAG" == "windows-x86_64" ]] && patterns+=("^fixs-build-.*\.zip$")
        for rx in "${patterns[@]}"; do
            hits=()
            for u in "${BUILD_URLS[@]}"; do
                b="${u##*/}"
                if [[ "$rx" == "^fixs-build-.*\.zip$" ]]; then
                    case "$b" in *-windows-x86_64.zip|*-linux-x86_64.zip|*-macos-x86_64.zip) continue ;; esac
                fi
                [[ "$b" =~ $rx ]] && hits+=("$u")
            done
            if [[ "${#hits[@]}" -eq 1 ]]; then ASSET_URL="${hits[0]}"; return 0; fi
            if [[ "${#hits[@]}" -gt 1 ]]; then
                echo "[ERROR] Release carries ${#hits[@]} build bundles for $PLATFORM_TAG:" >&2
                printf '        %s\n' "${hits[@]##*/}" >&2
                echo "        nothing says which to install. Retire the stale one." >&2
                return 1
            fi
        done
        echo "[ERROR] no build bundle for $PLATFORM_TAG (looked for" >&2
        echo "        fixs-build-<ver>-$PLATFORM_TAG.zip, then fixs-build-<ver>.zip):" >&2
        printf '        %s\n' "${BUILD_URLS[@]##*/}" >&2
        return 1
    }
    select_build_asset || exit 1
    ASSET_NAME="$(basename "$ASSET_URL")"
    SHA="$(json_field "$RELEASE_JSON" target_commitish)"
    PUBLISHED_AT="$(json_field "$RELEASE_JSON" published_at)"
    PRERELEASE="$(grep -o '"prerelease":[[:space:]]*[a-z]*' "$RELEASE_JSON" | head -n1 | grep -o 'true\|false')"
fi

# State the resolution in full. A rolling tag's asset is named after the nearest
# annotated tag plus a git-describe suffix, so 'latest' unpacks a zip called
# fixs-build-v0.9.0-alpha-1-g65f2970d.zip - which reads like the alpha was
# installed instead of what was asked for. Printing tag + commit + asset together
# is what makes the two distinguishable.
if [[ -n "$ZIP_FILE" ]]; then
    echo "=== Installing a local FIXS build zip ==="
else
    echo "=== Fetching the FIXS build from $REPO (public, no auth) ==="
fi
echo "  release:   $VERSION$([[ "$PRERELEASE" == "true" ]] && echo '  (rolling prerelease - always re-fetched)')"
echo "  commit:    ${SHA:0:7}"
echo "  asset:     $ASSET_NAME"
echo "  published: $PUBLISHED_AT"
echo "  into:      $OUTPUT_DIR"

# Skip only when the release is IMMUTABLE. The rolling prereleases republish in
# place under a fixed tag, so a matching tag does NOT mean the local bundle is
# current. This reads the 'prerelease' flag rather than hardcoding which tags are
# rolling - the hardcoded list this replaces agreed with the flag only by
# coincidence, and would have skipped a re-fetch for any newly named channel.
if [[ -z "$ZIP_FILE" && -f "$VERSION_FILE" && "$PRERELEASE" != "true" ]]; then
    current="$(head -n1 "$VERSION_FILE" | tr -d '[:space:]')"
    if [[ "$current" == "$VERSION" ]]; then
        echo "FIXS $VERSION is already installed (delete $VERSION_FILE to force)."
        exit 0
    fi
fi

# --- The build zip ---------------------------------------------------------
if [[ -n "$ZIP_FILE" ]]; then
    ZIP_PATH="$ZIP_FILE"
    echo "Installing the local $ASSET_NAME (no download, no checksum) ..."
else
    ZIP_PATH="$TMP_DIR/$ASSET_NAME"
    grep -o '"browser_download_url":[[:space:]]*"[^"]*"' "$RELEASE_JSON" \
        | sed 's/.*"\(https[^"]*\)"$/\1/' > "$TMP_DIR/release_urls.txt"
    echo "Downloading $ASSET_NAME ..."
    get_asset "$ASSET_URL" "$ZIP_PATH" "$(lists_sidecar "$ASSET_URL" "$TMP_DIR/release_urls.txt")"
fi

echo "Extracting to $OUTPUT_DIR ..."
# The Windows-packed zip ships some directories without their EXECUTE bit (e.g.
# CommonLib/YAMLMatlab/Tests/Data is drw-rw-r--). Without x on a directory it
# cannot be traversed, so rm cannot reach - let alone unlink - what is inside,
# and a SECOND run died with "Permission denied". No sudo involved: we own the
# tree, it is just un-traversable. u+rwX restores read/write everywhere and
# execute on DIRECTORIES only (capital X). Proper fix is packing traversable
# directories upstream.
[[ -e "$OUTPUT_DIR" ]] && chmod -R u+rwX "$OUTPUT_DIR" 2>/dev/null || true
rm -rf "$OUTPUT_DIR"
mkdir -p "$OUTPUT_DIR"
# The release zip is built on Windows (backslash path separators); unzip converts
# them to a proper tree but returns 1 (warning). Only exit >=2 is a real error.
set +e
unzip -q "$ZIP_PATH" -d "$OUTPUT_DIR"; unzip_rc=$?
set -e
[[ "$unzip_rc" -le 1 ]] || { echo "[ERROR] unzip failed (exit $unzip_rc)." >&2; exit "$unzip_rc"; }

# --- Normalize bundled shell scripts to LF + restore the exec bit ----------
# The release zip is built on Windows: bundled *.sh files carry CRLF endings and
# no Unix exec bit. A trailing CR corrupts the shebang ("bash\r", reported by the
# kernel as "no such file or directory"). Remove once FIXS pins *.sh to LF via
# .gitattributes eol=lf.
echo "Normalizing bundled shell scripts (CRLF -> LF, +x) ..."
normalized=0
while IFS= read -r -d '' sh; do
    tmp="$sh.lffix.$$"
    if tr -d '\r' < "$sh" > "$tmp" && ! cmp -s "$sh" "$tmp"; then
        mv "$tmp" "$sh"; normalized=$((normalized + 1))
    else
        rm -f "$tmp"
    fi
    chmod +x "$sh" 2>/dev/null || true
done < <(find "$OUTPUT_DIR" -type f -name '*.sh' -print0)
echo "  normalized $normalized script(s) to LF"

# --- The native runtime ----------------------------------------------------
# The build zip ships libsumo HEADERS only (bin/ is ~413 MB), but TrafficLayer
# links libsumocpp.lib and loads the runtime at startup, so a headers-only
# install dies with "Unable to locate SUMO library directory".
echo "Fetching the native runtime from the '$DEPS_TAG' release ..."
DEPS_JSON="$TMP_DIR/native-deps.json"
api_get "$API/releases/tags/$DEPS_TAG" "$DEPS_JSON" \
    || { echo "[ERROR] Could not read the '$DEPS_TAG' release at $REPO." >&2; exit 1; }
# ---------------------------------------------------------------------------
# Pick ONE native-runtime asset. See the long note in update_fixs.ps1: this was
# 'libsumo-[^"]*\.zip | head -n1', unanchored in the middle, so it matched both
# libsumo-1.22.0.zip and libsumo-1.22.0-linux-x86_64.zip once the Linux port
# published the latter - and head -n1 silently picked whichever the API listed
# first. Match exact names, or an ANCHORED version-shaped pattern that a platform
# suffix cannot satisfy, and treat "more than one" as an error rather than a
# coin toss.
# ---------------------------------------------------------------------------
DEP_URLS=()
while IFS= read -r _u; do
    [[ -n "$_u" ]] && DEP_URLS+=("$_u")
done < <(grep -o '"browser_download_url":[[:space:]]*"[^"]*"' "$DEPS_JSON" \
         | sed 's/.*"\(https[^"]*\)"$/\1/')
# Guarded here rather than inside the loop below: under `set -u`, expanding an
# empty array is itself an error on bash < 4.4, and that crash would replace the
# real diagnosis ("the release has no assets") with an unbound-variable trace.
[[ "${#DEP_URLS[@]}" -gt 0 ]] \
    || { echo "[ERROR] the '$DEPS_TAG' release lists no downloadable assets." >&2; exit 1; }

# BUILD_INFO.txt ships inside the bundle and records the SUMO version it was
# actually built against. TrafficLayer links a specific libsumocpp.lib, so a
# runtime from another version loads and then dies at the first libsumo call.
SUMO_VER="$(sed -n 's/^[[:space:]]*SUMO:[[:space:]]\+\([0-9][0-9.]*\)[[:space:]]*$/\1/p' \
            "$OUTPUT_DIR/BUILD_INFO.txt" 2>/dev/null | head -n1 || true)"

SELECTED_URL=""
select_native_asset() {   # <component> <version-or-empty>
    local comp="$1" ver="$2" url base rx want
    local -a hits
    # A pin that matches nothing is fatal, not a hint: quietly installing another
    # version yields a runtime that does not match the bundle it was built for,
    # and nothing downstream would catch that.
    if [[ -n "$ver" ]]; then
        for want in "$comp-$ver-$PLATFORM_TAG.zip" "$comp-$ver.zip"; do
            for url in "${DEP_URLS[@]}"; do
                if [[ "${url##*/}" == "$want" ]]; then SELECTED_URL="$url"; return 0; fi
            done
        done
        echo "[ERROR] this bundle was built against $comp $ver, but the '$DEPS_TAG' release" >&2
        echo "        carries no $comp-$ver-$PLATFORM_TAG.zip (nor $comp-$ver.zip)." >&2
        return 1
    fi
    for rx in "^${comp}-[0-9][0-9.]*-${PLATFORM_TAG}\.zip$" "^${comp}-[0-9][0-9.]*\.zip$"; do
        hits=()
        for url in "${DEP_URLS[@]}"; do
            base="${url##*/}"
            [[ "$base" =~ $rx ]] && hits+=("$url")
        done
        if [[ "${#hits[@]}" -eq 1 ]]; then SELECTED_URL="${hits[0]}"; return 0; fi
        if [[ "${#hits[@]}" -gt 1 ]]; then
            echo "[ERROR] '$DEPS_TAG' carries ${#hits[@]} $comp assets for $PLATFORM_TAG and" >&2
            printf '        %s\n' "${hits[@]##*/}" >&2
            echo "        nothing says which to install. Retire the stale one." >&2
            return 1
        fi
    done
    echo "[ERROR] no $comp asset for $PLATFORM_TAG on the '$DEPS_TAG' release" >&2
    echo "        (looked for $comp-<ver>-$PLATFORM_TAG.zip, then $comp-<ver>.zip)." >&2
    return 1
}

select_native_asset libsumo "$SUMO_VER" || exit 1
DEP_URL="$SELECTED_URL"
echo "  downloading ${DEP_URL##*/} ..."
printf '%s\n' "${DEP_URLS[@]}" > "$TMP_DIR/deps_urls.txt"
get_asset "$DEP_URL" "$TMP_DIR/libsumo.zip" "$(lists_sidecar "$DEP_URL" "$TMP_DIR/deps_urls.txt")"
# Extracting into CommonLib/ reproduces the <component>/bin layout the
# executables already search; any future runtime asset lands the same way.
set +e
unzip -q -o "$TMP_DIR/libsumo.zip" -d "$OUTPUT_DIR/CommonLib"; unzip_rc=$?
set -e
[[ "$unzip_rc" -le 1 ]] || { echo "[ERROR] unzip of the native runtime failed (exit $unzip_rc)." >&2; exit "$unzip_rc"; }

# Validate against the platform we actually selected for. This check used to
# demand libsumocpp.lib + *.dll unconditionally - Windows artifacts that a Linux
# runtime can never contain - so a correct Linux install failed here even when the
# right asset had been fetched. Keying both the selection and the check off
# $PLATFORM_TAG is what stops them from drifting apart again.
SUMO_BIN="$OUTPUT_DIR/CommonLib/libsumo/bin"
if [[ "$PLATFORM_TAG" == windows-* ]]; then
    sentinel="libsumocpp.lib"; libglob="*.dll"; libword="DLLs"
else
    sentinel="libtracicpp.so"; libglob="*.so";  libword="shared libraries"
fi
n="$(find "$SUMO_BIN" -maxdepth 1 -name "$libglob" 2>/dev/null | wc -l | tr -d '[:space:]')"
if [[ ! -f "$SUMO_BIN/$sentinel" || "$n" -eq 0 ]]; then
    echo "[ERROR] the native runtime extracted but $SUMO_BIN has no $sentinel / no $libword." >&2
    echo "        Fetched ${DEP_URL##*/} for platform $PLATFORM_TAG." >&2
    exit 1
fi
echo "  native runtime ready ($n $libword)"

# --- Version marker --------------------------------------------------------
# Written LAST and only on success: an incomplete bundle stamped as good would be
# reported as already-installed by the skip above, and TrafficLayer would not
# fail until startup.
if [[ "$PRERELEASE" == "true" ]]; then STAMP="$VERSION ($PUBLISHED_AT)"; else STAMP="$VERSION"; fi
cat > "$VERSION_FILE" <<EOF
$STAMP
Fetched: $(date '+%Y-%m-%d %H:%M:%S')
Source: ${ZIP_FILE:-$REPO}
Commit: ${SHA:0:7}
Zip: $ASSET_NAME
EOF

echo ""
echo "FIXS $VERSION is ready in $OUTPUT_DIR"
if [[ -f "$OUTPUT_DIR/BUILD_INFO.txt" ]]; then
    echo ""
    echo "Build details:"
    head -n 15 "$OUTPUT_DIR/BUILD_INFO.txt"
fi
