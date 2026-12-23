#!/bin/bash
# Install apt packages on a GitHub-hosted Ubuntu runner.
#
# The runner image also lists packages.microsoft.com, which holds nothing
# usdRig installs; when it is down, `apt-get update` fails and takes the job
# with it. Drop that source, and retry downloads from the ones that are left.
#
# Usage: tools/ci_apt_install.sh PACKAGE...
set -euo pipefail

while IFS= read -r list; do
    echo "ignoring apt source $list"
    sudo rm -f "$list"
done < <(grep -rl 'packages\.microsoft\.com' /etc/apt/sources.list.d || true)

sudo apt-get -o Acquire::Retries=5 update -qq
sudo apt-get -o Acquire::Retries=5 install -y --no-install-recommends "$@"
