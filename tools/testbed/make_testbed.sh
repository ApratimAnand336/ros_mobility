#!/bin/bash
# Create or update the ros_mobility TEST BED Unity project (docs/TESTBED.md).
# A separate project (default ~/mobility_testbed): copies of ROS_unity's rover prefab,
# settings and CoupledDiff scripts (the copy of MobilityBridge.cs gets the test bed patch:
# own steering motor + worm lock), plus the test bed scripts. ~/ROS_unity is only READ.
# Re-run after changing anything in tools/testbed/unity (or in ROS_unity's CoupledDiff).
set -e
PROJ=${PROJ:-$HOME/ROS_unity/unity}
TB=${TB:-$HOME/mobility_testbed}
HERE=$(cd "$(dirname "$0")" && pwd)
if [ ! -d "$TB/Assets" ]; then
  echo "creating $TB"
  mkdir -p "$TB/Assets/PreFabs" "$TB/Assets/Scripts" "$TB/Library"
  cp -r "$PROJ/ProjectSettings" "$PROJ/Packages" "$TB/"
  cp -al "$PROJ/Library/PackageCache" "$TB/Library/"
  for d in urdf_full_withdifferential Materials Settings Editor; do
    cp -r "$PROJ/Assets/$d" "$PROJ/Assets/$d.meta" "$TB/Assets/"
  done
  cp "$PROJ"/Assets/PreFabs/urdf_full_withdifferential_coupled.prefab* "$TB/Assets/PreFabs/"
fi
rm -rf "$TB/Assets/Scripts/CoupledDiff"
cp -r "$PROJ/Assets/Scripts/CoupledDiff" "$PROJ/Assets/Scripts/CoupledDiff.meta" "$TB/Assets/Scripts/"
python3 "$HERE/patch_bridge.py" "$TB/Assets/Scripts/CoupledDiff/MobilityBridge.cs"
mkdir -p "$TB/Assets/TestBed/Editor"
cp "$HERE"/unity/*.cs "$TB/Assets/TestBed/"
cp "$HERE"/unity/Editor/*.cs "$TB/Assets/TestBed/Editor/"
cp "$PROJ/../unity/Tools/MobilityBridgeTest/BridgeTestRunner.cs" "$TB/Assets/TestBed/" 2>/dev/null \
  || cp "$HOME/ROS_unity/unity/Tools/MobilityBridgeTest/BridgeTestRunner.cs" "$TB/Assets/TestBed/"
echo "test bed project ready: $TB"
