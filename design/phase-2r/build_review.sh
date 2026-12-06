#!/usr/bin/env bash
set -euo pipefail
distribution=${1:?Pass the path to the extracted Sweet Home 3D 7.5 Linux distribution}
compiler=${2:?Pass the path to ECJ 3.26.0}
mode=${3:-all}
case "$mode" in all|save|render) ;; *) exit 2 ;; esac
source_dir=$(cd -- "$(dirname -- "$0")" && pwd)
scratch=$(mktemp -d)
trap 'rm -r -- "$scratch"' EXIT
mkdir -p "$scratch/meshes" "$scratch/classes"
python3 "$source_dir/make_meshes.py" "$scratch/meshes"
java="$distribution/runtime/bin/java"
classpath="$scratch/classes"
for jar in "$distribution"/lib/*.jar "$distribution"/lib/java3d-1.6/*.jar; do
    case "$jar" in "$distribution"/lib/j3dcore.jar|"$distribution"/lib/j3dutils.jar|"$distribution"/lib/vecmath.jar) continue ;; esac
    classpath="$classpath:$jar"
done
"$java" -jar "$compiler" -8 -proc:none -cp "$classpath" -d "$scratch/classes" "$source_dir/BuildPlayroom.java"
"$java" -Xmx2g -Duser.language=en -Duser.country=US -Duser.timezone=UTC \
    -Djava.library.path="$distribution/lib/java3d-1.6:$distribution/lib/yafaray" \
    -Djogamp.gluegen.UseTempJarCache=false -cp "$classpath" \
    BuildPlayroom "$scratch/meshes" "$source_dir" "$mode"
if [[ "$mode" != save ]]; then
    sed -i 's/[[:blank:]]*$//' "$source_dir/floor-plan.svg"
fi
