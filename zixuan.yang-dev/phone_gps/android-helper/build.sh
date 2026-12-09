#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SDK_ROOT="${ANDROID_SDK_ROOT:-${ANDROID_HOME:-/usr/lib/android-sdk}}"
if [[ -z "${JAVA_HOME:-}" && -x /usr/lib/jvm/java-17-openjdk-arm64/bin/javac ]]; then
    export JAVA_HOME=/usr/lib/jvm/java-17-openjdk-arm64
fi
[[ -z "${JAVA_HOME:-}" ]] || export PATH="$JAVA_HOME/bin:$PATH"
ANDROID_JAR="${ANDROID_JAR:-}"
if [[ -z "$ANDROID_JAR" ]]; then
    while IFS= read -r candidate; do
        [[ ! -f "$candidate" ]] || ANDROID_JAR="$candidate"
    done < <(find "$SDK_ROOT/platforms" -name android.jar 2>/dev/null | sort -V)
fi
if [[ -z "$ANDROID_JAR" || ! -f "$ANDROID_JAR" ]]; then
    echo "Android platform android.jar not found. Set ANDROID_SDK_ROOT or ANDROID_JAR." >&2
    exit 1
fi
resolve_tool() {
    local name="$1" candidate found
    found="$(command -v "$name" || true)"
    if [[ -n "$found" ]]; then printf '%s\n' "$found"; return; fi
    for candidate in "$SDK_ROOT"/build-tools/*/"$name"; do
        if [[ -x "$candidate" ]]; then printf '%s\n' "$candidate"; return; fi
    done
    echo "Required build tool not found: $name" >&2
    return 1
}
JAVAC="$(resolve_tool javac)"
AAPT="$(resolve_tool aapt)"
ZIP="$(resolve_tool zip)"
ZIPALIGN="$(resolve_tool zipalign)"
APKSIGNER="$(resolve_tool apksigner)"
KEYTOOL="$(resolve_tool keytool)"
DEX="${DALVIK_EXCHANGE:-$(command -v dalvik-exchange || true)}"
[[ -n "$DEX" ]] || DEX="$(resolve_tool dx)"
OUT="$HERE/build"
APP_ID="${PHONE_GPS_APPLICATION_ID:-org.robotworkspace.phonegps}"
MANIFEST="$HERE/AndroidManifest.xml"
if [[ "$APP_ID" != org.robotworkspace.phonegps ]]; then
    if [[ ! "$APP_ID" =~ ^[a-z][a-z0-9_]*(\.[a-z][a-z0-9_]*)+$ ]]; then
        echo "Invalid PHONE_GPS_APPLICATION_ID" >&2; exit 1
    fi
    OUT="$OUT/$APP_ID"
    mkdir -p "$OUT"
    MANIFEST="$OUT/AndroidManifest.xml"
    sed -e "s/package=\"org.robotworkspace.phonegps\"/package=\"$APP_ID\"/" \
        -e "s/android:taskAffinity=\"org.robotworkspace.phonegps.navigation\"/android:taskAffinity=\"$APP_ID.navigation\"/g" \
        -e 's/android:label="手机导航与定位"/android:label="LightNav 步行导航"/' \
        "$HERE/AndroidManifest.xml" > "$MANIFEST"
fi
CLASSES="$OUT/classes"
mkdir -p "$CLASSES"
find "$CLASSES" -type f -name '*.class' -delete
find "$HERE/src" -type f -name '*.java' > "$OUT/sources.list"
"$JAVAC" -encoding UTF-8 -source 8 -target 8 -bootclasspath "$ANDROID_JAR" \
    -d "$CLASSES" @"$OUT/sources.list"
"$DEX" --dex --min-sdk-version=23 --output="$OUT/classes.dex" "$CLASSES"
ASSET_ARGS=()
[[ ! -d "$HERE/assets" ]] || ASSET_ARGS=(-A "$HERE/assets")
"$AAPT" package -f -M "$MANIFEST" -I "$ANDROID_JAR" "${ASSET_ARGS[@]}" -F "$OUT/unsigned.apk"
"$ZIP" -q -j "$OUT/unsigned.apk" "$OUT/classes.dex"
"$ZIPALIGN" -f 4 "$OUT/unsigned.apk" "$OUT/aligned.apk"
KEYSTORE="${PHONE_GPS_KEYSTORE:-${AMAP_SIGNING_KEYSTORE:-$OUT/debug.keystore}}"
SIGNER_PASS=pass:android
KEYTOOL_PASS=(-storepass android -keypass android)
if [[ -n "${PHONE_GPS_KEYSTORE_PASSWORD_FILE:-}" ]]; then
    SIGNER_PASS="file:$PHONE_GPS_KEYSTORE_PASSWORD_FILE"
    KEYTOOL_PASS=(-storepass:file "$PHONE_GPS_KEYSTORE_PASSWORD_FILE" -keypass:file "$PHONE_GPS_KEYSTORE_PASSWORD_FILE")
fi
if [[ ! -f "$KEYSTORE" ]]; then
    if [[ -n "${PHONE_GPS_KEYSTORE:-${AMAP_SIGNING_KEYSTORE:-}}" ]]; then
        echo "Configured signing keystore does not exist; refusing to replace the app identity." >&2
        exit 1
    fi
    "$KEYTOOL" -genkeypair -keystore "$KEYSTORE" "${KEYTOOL_PASS[@]}" \
        -alias androiddebugkey -dname "CN=Android Debug,O=Android,C=US" \
        -keyalg RSA -keysize 2048 -validity 10000 >/dev/null 2>&1
fi
"$APKSIGNER" sign --ks "$KEYSTORE" --ks-key-alias androiddebugkey \
    --ks-pass "$SIGNER_PASS" --out "$OUT/phone-gps-helper.apk" "$OUT/aligned.apk"
"$APKSIGNER" verify "$OUT/phone-gps-helper.apk"
printf '%s\n' "$OUT/phone-gps-helper.apk"
