#!/bin/bash
# bin/gen_schema.sh -- generate the codeless RigExec schema plugin from
# schema.usda and the generatedOps.usda it sublayers. The POSIX twin of
# gen_schema.bat.
#
# Writes into plugin/rigExecSchema/resources, which is CHECKED IN: run it only
# after editing libs/rigExecSchema/schema.usda or regenerating
# generatedOps.usda (cmake --build build --target rigExecRegenerateOpsSchema),
# and review the diff.
set -euo pipefail
. "$(dirname "${BASH_SOURCE[0]:-$0}")/_env.sh"

rigexec_require_python
rigexec_require_usd "$USD/bin/usdGenSchema"

cd "$RIG/libs/rigExecSchema"
# usdGenSchema generates only the classes of the layer it reads.
composed="$(mktemp -d)"
trap 'rm -rf "$composed"' EXIT
"$PY" ../../tools/compose_schema.py schema.usda "$composed/schema.usda"
"$PY" "$USD/bin/usdGenSchema" "$composed/schema.usda" ../../plugin/rigExecSchema/resources

# Substitute the build-system placeholders for a codeless resource plugin. The
# generated plugInfo names a LibraryPath that a codeless schema has no library
# for, and Plug refuses to load the plugin while it is present.
"$PY" - <<'PY'
import io
p = '../../plugin/rigExecSchema/resources/plugInfo.json'
s = io.open(p, encoding='utf-8').read()
s = s.replace('"LibraryPath": "@PLUG_INFO_LIBRARY_PATH@", ', '')
s = s.replace('"@PLUG_INFO_RESOURCE_PATH@"', '"."')
s = s.replace('"@PLUG_INFO_ROOT@"', '"."')
io.open(p, 'w', encoding='utf-8').write('\n'.join(line.rstrip() for line in s.splitlines()) + '\n')
p = '../../plugin/rigExecSchema/resources/generatedSchema.usda'
s = io.open(p, encoding='utf-8').read().replace('DCC apps', 'applications')
io.open(p, 'w', encoding='utf-8').write('\n'.join(line.rstrip() for line in s.splitlines()) + '\n')
PY
echo "regenerated plugin/rigExecSchema/resources -- review the diff before committing"
