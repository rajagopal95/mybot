#!/usr/bin/env python3
"""Give the forks collision boxes and let the slider rise higher."""
import re
import shutil
from pathlib import Path

path = Path.home() / 'mybot_ws/src/mybot/mybot_description/urdf/fork_redesigned.urdf.xacro'
text = path.read_text()
if 'fork_tine_collision' in text:
    raise SystemExit('Already applied.')
shutil.copy(path, str(path) + '.before_lift')

for link, xyz in (('fork_left_link_1', '-0.017 0.25 0.02'),
                  ('fork_right_link_1', '0.02 0.25 0.017')):
    block = ('  <collision name="fork_tine_collision">\n'
             f'    <origin xyz="{xyz}" rpy="0 0 0"/>\n'
             '    <geometry><box size="0.04 0.5 0.04"/></geometry>\n'
             '  </collision>\n')
    text, n = re.subn(rf'(<link name="{link}">.*?)(</link>)',
                      lambda m: m[1] + block + m[2], text, count=1, flags=re.S)
    assert n == 1, link
    grip = (f'<gazebo reference="{link}">\n  <mu1>1.0</mu1>\n  <mu2>1.0</mu2>\n'
            '  <kp>100000.0</kp>\n  <kd>100.0</kd>\n</gazebo>\n\n')
    text = text.replace('</robot>', grip + '</robot>')

text, n = re.subn(r'(<joint name="Slider_128" type="prismatic">.*?lower=")[^"]*(")',
                  r'\g<1>-0.03\2', text, count=1, flags=re.S)
assert n == 1, 'Slider_128 limit'
path.write_text(text)
print('Done:', path)
