"""Procedural visual ocean mesh; deliberately not a hydrodynamics solver."""
from pathlib import Path
import math
root = Path(__file__).resolve().parents[1]
meshdir = root/'meshes/ocean'
meshdir.mkdir(exist_ok=True)
n = 160
vertices, normals, colors = [], [], []
waves = [(0.14, .8, .25, .3), (.07, 1.8, -.45, 1.2), (.035, 3.4, .8, 2.5)]
for j in range(n+1):
    for i in range(n+1):
        x,y = (i/n-.5)*50, (j/n-.5)*50
        z = dx = dy = 0.
        for a,k,d,p in waves:
            theta = k*(x*math.cos(d)+y*math.sin(d))+p
            z += a*math.sin(theta)
            dx += a*k*math.cos(d)*math.cos(theta)
            dy += a*k*math.sin(d)*math.cos(theta)
        vertices.extend((x,y,z))
        norm = math.sqrt(1+dx*dx+dy*dy)
        normals.extend((-dx/norm,-dy/norm,1/norm))
        crest = max(0., (z-.09)/.15)
        colors.extend((.025+.12*crest,.19+.24*crest,.28+.25*crest,1.))
indices=[]
for j in range(n):
    for i in range(n):
        a=j*(n+1)+i
        for v in (a,a+1,a+n+2,a,a+n+2,a+n+1):
            indices.extend((v,v,v))
def source(name, data, stride, params):
    return f'<source id="{name}"><float_array id="{name}-array" count="{len(data)}">'+ ' '.join(f'{v:.6f}' for v in data)+f'</float_array><technique_common><accessor source="#{name}-array" count="{len(data)//stride}" stride="{stride}">'+''.join(f'<param name="{p}" type="float"/>' for p in params)+'</accessor></technique_common></source>'
dae='''<?xml version="1.0"?><COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1"><asset><unit meter="1" name="meter"/><up_axis>Z_UP</up_axis></asset><library_geometries><geometry id="ocean"><mesh>'''
dae+=source('pos',vertices,3,'XYZ')+source('norm',normals,3,'XYZ')+source('color',colors,4,'RGBA')
dae+='<vertices id="verts"><input semantic="POSITION" source="#pos"/></vertices>'
dae+=f'<triangles count="{2*n*n}"><input semantic="VERTEX" source="#verts" offset="0"/><input semantic="NORMAL" source="#norm" offset="1"/><input semantic="COLOR" source="#color" offset="2" set="0"/><p>'+ ' '.join(map(str,indices))+'</p></triangles></mesh></geometry></library_geometries><library_visual_scenes><visual_scene id="Scene"><node id="sea"><instance_geometry url="#ocean"/></node></visual_scene></library_visual_scenes><scene><instance_visual_scene url="#Scene"/></scene></COLLADA>'
(meshdir/'ocean.dae').write_text(dae,encoding='utf-8')
p=root/'world/aubo.world'
s=p.read_text(encoding='utf-8')
start=s.index('    <!-- Sculpted visual sea') if '    <!-- Sculpted visual sea' in s else s.index('    <!-- 海面')
s=s[:start]+'''    <!-- Sculpted visual sea: static geometry, no collision or buoyancy. -->
    <model name="sea"><static>true</static><pose>0 0 0.32 0 0 0</pose>
      <link name="surface"><visual name="waves"><cast_shadows>false</cast_shadows>
        <geometry><mesh><uri>model://aubo_sim/meshes/ocean/ocean.dae</uri></mesh></geometry>
        <material><ambient>0.06 0.22 0.30 1</ambient><diffuse>0.06 0.28 0.38 1</diffuse>
          <specular>0.8 0.9 1 1</specular><shininess>100</shininess>
          <pbr><metal><metalness>0.5</metalness><roughness>0.18</roughness></metal></pbr></material>
      </visual></link>
    </model>
    <scene><ambient>0.5 0.55 0.65 1</ambient><background>0.58 0.73 0.86 1</background>
      <shadows>true</shadows><sky><clouds><speed>2</speed><direction>0.7</direction><humidity>0.35</humidity></clouds></sky>
      <fog><type>linear</type><color>0.58 0.73 0.82 1</color><start>18</start><end>55</end></fog>
    </scene>
  </world>
</sdf>
'''
p.write_text(s,encoding='utf-8')
