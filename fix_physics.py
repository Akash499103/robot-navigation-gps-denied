import re

model_path = None

# Find the waffle model.sdf
import os
for root, dirs, files in os.walk('/'):
    for f in files:
        if f == 'model.sdf' and 'waffle' in root:
            model_path = os.path.join(root, f)
            break
    if model_path:
        break

if not model_path:
    print("ERROR: Could not find waffle model.sdf")
    print("Run: find / -name 'model.sdf' 2>/dev/null | grep waffle")
else:
    print(f"Found: {model_path}")
    with open(model_path, 'r') as f:
        content = f.read()
    print(content[:500])
