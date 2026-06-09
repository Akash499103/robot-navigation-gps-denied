#!/bin/bash
# Run this ONCE to install ArUco Gazebo models
echo "Setting up ArUco Gazebo models..."

GAZEBO_MODELS=~/.gazebo/models

# Create model directories
for mid in 0 1 2 3 4; do
    mkdir -p $GAZEBO_MODELS/aruco_marker_$mid/materials/textures
    mkdir -p $GAZEBO_MODELS/aruco_marker_$mid/materials/scripts
done

# Generate marker images and model files
python3 << 'PYEOF'
import cv2
import numpy as np
import os

home = os.path.expanduser('~')
base = f"{home}/.gazebo/models"

markers = {0:"left_corridor", 1:"near_stair", 2:"kalpana_room",
           3:"conference_room", 4:"right_corridor"}

aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)

for mid, name in markers.items():
    model_dir = f"{base}/aruco_marker_{mid}"
    tex_dir   = f"{model_dir}/materials/textures"
    scr_dir   = f"{model_dir}/materials/scripts"

    # Generate PNG
    img = cv2.aruco.generateImageMarker(aruco_dict, mid, 512)
    bordered = cv2.copyMakeBorder(img, 40,40,40,40, cv2.BORDER_CONSTANT, value=255)
    cv2.imwrite(f"{tex_dir}/aruco_{mid}.png", bordered)

    # Material script
    open(f"{scr_dir}/aruco_{mid}.material", 'w').write(f"""material aruco_material_{mid}
{{
    technique
    {{
        pass
        {{
            lighting off
            texture_unit
            {{
                texture aruco_{mid}.png
                filtering none
            }}
        }}
    }}
}}
""")

    # model.config
    open(f"{model_dir}/model.config", 'w').write(f"""<?xml version="1.0"?>
<model>
  <n>aruco_marker_{mid}</n>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
  <description>ArUco marker {mid} - {name}</description>
</model>
""")

    # model.sdf
    open(f"{model_dir}/model.sdf", 'w').write(f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="aruco_marker_{mid}">
    <static>true</static>
    <link name="link">
      <visual name="visual">
        <geometry>
          <box><size>0.01 0.3 0.3</size></box>
        </geometry>
        <material>
          <script>
            <uri>model://aruco_marker_{mid}/materials/scripts</uri>
            <uri>model://aruco_marker_{mid}/materials/textures</uri>
            <n>aruco_material_{mid}</n>
          </script>
        </material>
      </visual>
    </link>
  </model>
</sdf>
""")
    print(f"  aruco_marker_{mid} ({name}) installed!")

print("Done!")
PYEOF

echo ""
echo "ArUco models installed to ~/.gazebo/models/"
echo "Restart Gazebo for changes to take effect."
