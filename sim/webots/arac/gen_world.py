"""Write spider.wbt from geometry.json (meshes already in worlds/meshes)."""
import json, os, sys, math
import numpy as np

OUT = sys.argv[1]
g = json.load(open(os.path.join(OUT, 'geometry.json')))
mm = lambda v: [x / 1000.0 for x in v]
f3 = lambda v: ' '.join(f'{x:.6g}' for x in v)

YAW = {0: -45, 1: 45, 2: -135, 3: 135}
NAMES = {0: 'on_sol', 1: 'on_sag', 2: 'arka_sol', 3: 'arka_sag'}
LEFT = {0: False, 1: True, 2: False, 3: True}   # simulasyonun +y tarafi

RED = '0.8 0.1 0.1'; BLACK = '0.1 0.1 0.1'; BLUE = '0.15 0.25 0.75'

def shape(url, color, rough=0.6):
    return (f'Shape {{ appearance PBRAppearance {{ baseColor {color} roughness {rough} metalness 0 }} '
            f'geometry Mesh {{ url ["{url}"] }} castShadows FALSE }}')

def phys(mass):
    i = 1.5e-5
    return (f'physics Physics {{ density -1 mass {mass} centerOfMass [ 0 0 0 ] '
            f'inertiaMatrix [{i} {i} {i}, 0 0 0] }}')

def motor(name):
    return (f'RotationalMotor {{ name "{name}" maxVelocity 7 maxTorque 0.25 '
            f'minPosition -1.62 maxPosition 1.62 }} PositionSensor {{ name "{name}_sensor" }}')

def leg(i):
    L = g['legs'][str(i)]
    side = L['tibia']; cm = '_m' if L['mirrored'] else ''
    P = mm(g['pivots'][str(i)]) + [0.0]
    FA = mm(L['femur_anchor']); TA = mm(g['tibia_anchor']); TIP = mm(g['tip_' + side])
    yaw = math.radians(YAW[i]); n = NAMES[i]
    return f'''
    DEF LEG_{n.upper()} HingeJoint {{
      jointParameters HingeJointParameters {{ axis 0 0 1 anchor {f3(P)} }}
      device [ {motor('coxa_' + str(i))} ]
      endPoint Solid {{
        translation {f3(P)}
        rotation 0 0 1 {yaw:.6f}
        name "coxa_{n}"
        children [
          {shape(f'meshes/coxa{cm}.stl', RED)}
          {shape(f'meshes/coxa_servos{cm}.stl', BLUE, 0.4)}
          HingeJoint {{
            jointParameters HingeJointParameters {{ axis 0 1 0 anchor {f3(FA)} }}
            device [ {motor('femur_' + str(i))} ]
            endPoint Solid {{
              translation {f3(FA)}
              name "femur_{n}"
              children [
                {shape('meshes/femur.stl', BLACK)}
                HingeJoint {{
                  jointParameters HingeJointParameters {{ axis 0 1 0 anchor {f3(TA)} }}
                  device [ {motor('tibia_' + str(i))} ]
                  endPoint Solid {{
                    translation {f3(TA)}
                    name "tibia_{n}"
                    contactMaterial "ayak"
                    children [
                      {shape(f'meshes/tibia_{side}.stl', RED)}
                      {shape(f'meshes/tibia_servo_{side}.stl', BLUE, 0.4)}
                    ]
                    boundingObject Pose {{ translation {f3(TIP)} children [ Sphere {{ radius 0.003 }} ] }}
                    {phys(0.022)}
                  }}
                }}
              ]
              {phys(0.008)}
            }}
          }}
        ]
        {phys(0.022)}
      }}
    }}'''

# camera looking at the robot from front-left-above
pos = np.array([0.42, 0.34, 0.26]); tgt = np.array([0.0, 0.0, 0.03])
d = tgt - pos; d /= np.linalg.norm(d)
yaw = math.atan2(d[1], d[0]); pitch = math.asin(-d[2])
cz, sz, cy, sy = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
R = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]) @ np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
ang = math.acos(max(-1, min(1, (np.trace(R) - 1) / 2)))
ax = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]); ax /= np.linalg.norm(ax)

wbt = f'''#VRML_SIM R2025a utf8


WorldInfo {{
  info [ "Spideresp - ESP32 + PCA9685 + 12x SG90 dort bacakli orumcek" ]
  title "Spideresp"
  basicTimeStep 4
  contactProperties [
    ContactProperties {{ material2 "ayak" coulombFriction [ 0.9 ] softCFM 0.0001 }}
  ]
}}
Viewpoint {{
  orientation {f3(ax)} {ang:.6f}
  position {f3(pos)}
  follow "Spideresp"
}}
Background {{ skyColor [ 0.72 0.78 0.86 ] }}
DirectionalLight {{ direction -0.4 -0.3 -1 intensity 2.2 castShadows TRUE }}
DirectionalLight {{ direction 0.5 0.6 -0.6 intensity 0.6 }}
DEF ZEMIN Solid {{
  name "zemin"
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColorMap ImageTexture {{ url [ "textures/grid.png" ] }}
        roughness 1 metalness 0
        textureTransform TextureTransform {{ scale 20 20 }}
      }}
      geometry Plane {{ size 2 2 }}
    }}
  ]
  boundingObject Plane {{ size 2 2 }}
}}
DEF SPIDER Robot {{
  translation 0 0 0.068
  name "Spideresp"
  controller "spider_gui"
  supervisor TRUE
  children [
    {shape('meshes/body.stl', BLACK)}
    {shape('meshes/body_servos.stl', BLUE, 0.4)}
{''.join(leg(i) for i in range(4))}
  ]
  boundingObject Pose {{ translation 0 0 0.008 children [ Box {{ size 0.11 0.092 0.026 }} ] }}
  physics Physics {{ density -1 mass 0.22 centerOfMass [ 0 0 0.005 ] inertiaMatrix [2e-4 2e-4 3e-4, 0 0 0] }}
}}
'''
os.makedirs(os.path.join(OUT, 'worlds'), exist_ok=True)
open(os.path.join(OUT, 'worlds', 'spider.wbt'), 'w', encoding='utf-8').write(wbt)
print('ok', os.path.join(OUT, 'worlds', 'spider.wbt'))
# ESP32 kodunu (src/main.cpp) calistiran ikinci dunya
wbt2 = wbt.replace('controller "spider_gui"', 'controller "spider_esp32"').replace('title "Spideresp"', 'title "Spideresp - ESP32 kodu"')
open(os.path.join(OUT, 'worlds', 'spider_esp32.wbt'), 'w', encoding='utf-8').write(wbt2)
print('ok', os.path.join(OUT, 'worlds', 'spider_esp32.wbt'))
