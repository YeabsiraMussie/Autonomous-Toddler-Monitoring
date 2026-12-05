#!/usr/bin/env bash
set -euo pipefail
distribution=${1:?Pass an absolute path to Sweet Home 3D 7.5}
compiler=${2:?Pass an absolute path to ECJ 3.26.0}
here=$(cd -- "$(dirname -- "$0")" && pwd)
scratch=$(mktemp -d)
trap 'rm -r -- "$scratch"' EXIT
classpath="$scratch"
for jar in "$distribution"/lib/*.jar "$distribution"/lib/java3d-1.6/*.jar; do
    case "$jar" in
        "$distribution"/lib/j3dcore.jar|"$distribution"/lib/j3dutils.jar|"$distribution"/lib/vecmath.jar) continue ;;
    esac
    classpath="$classpath:$jar"
done
java="$distribution/runtime/bin/java"
mkdir -p "$here/export"
"$java" -jar "$compiler" -8 -proc:none -cp "$classpath" -d "$scratch" "$here/ExportPlayroom.java"
"$java" -Xmx1g -Djava.library.path="$distribution/lib/java3d-1.6" \
    -Djogamp.gluegen.UseTempJarCache=false -cp "$classpath" ExportPlayroom \
    "$here/toddler_playroom.sh3d" "$here/export/toddler_playroom.obj"
