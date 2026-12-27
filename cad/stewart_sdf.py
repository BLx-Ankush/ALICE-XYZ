"""SDFormat export of ALICE with six spherical closure joints and no head weld."""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
def v(x):return ' '.join(format(float(t),'.16g') for t in x)
def vals(n,k):return np.fromstring(n.get(k,'0 0 0'),sep=' ')
def put(node,key,value):
    c=ET.SubElement(node,key)
    c.text=str(value)
    return c
def export(xml,urdf):
    mj=ET.parse(xml)
    tree=ET.parse(urdf)
    sdf=ET.Element('sdf',version='1.11')
    model=ET.SubElement(sdf,'model',name='ALICE_23DOF',canonical_link='pelvis')
    by_name={l.get('name'):l for l in tree.findall('link')}
    def walk(node,parent,origin):
        n=node.get('name')
        frame=origin+vals(node,'pos')
        link=ET.SubElement(model,'link',name=n)
        put(link,'pose',v(frame)+' 0 0 0')
        data=by_name[n]
        t=data.find('inertial')
        inertial=ET.SubElement(link,'inertial')
        put(inertial,'pose',t.find('origin').get('xyz')+' 0 0 0')
        put(inertial,'mass',t.find('mass').get('value'))
        mat=ET.SubElement(inertial,'inertia')
        for k,x in t.find('inertia').items():put(mat,k,x)
        for vis in data.findall('visual'):
            a=ET.SubElement(link,'visual',name=vis.get('name'))
            put(a,'pose',vis.find('origin').get('xyz')+' 0 0 0')
            g=ET.SubElement(ET.SubElement(a,'geometry'),'mesh')
            put(g,'uri',vis.find('geometry/mesh').get('filename'))
            m=ET.SubElement(a,'material')
            for field in ['ambient','diffuse']:put(m,field,vis.find('material/color').get('rgba'))
        for i,c in enumerate(data.findall('collision')):
            a=ET.SubElement(link,'collision',name='collision_'+str(i))
            put(a,'pose',c.find('origin').get('xyz')+' '+c.find('origin').get('rpy','0 0 0'))
            shape=c.find('geometry')[0]
            g=ET.SubElement(ET.SubElement(a,'geometry'),shape.tag)
            for k,x in shape.items():put(g,k,x)
        if parent and n!='head_plate':
            mjoint=node.find('joint')
            if mjoint is None:name,typ='torso_mount','fixed'
            else:
                name=mjoint.get('name')
                typ={'ball':'ball','slide':'prismatic','hinge':'revolute'}[mjoint.get('type','hinge')]
            j=ET.SubElement(model,'joint',name=name,type=typ)
            put(j,'parent',parent)
            put(j,'child',n)
            if typ in ('prismatic','revolute'):
                axis=ET.SubElement(j,'axis')
                put(axis,'xyz',mjoint.get('axis'))
                if mjoint.get('range'):
                    limit=ET.SubElement(axis,'limit')
                    for tag,tval in zip(['lower','upper'],mjoint.get('range').split()):put(limit,tag,tval)
                put(ET.SubElement(axis,'dynamics'),'damping',mjoint.get('damping','0'))
                if name.endswith('__opposed'):
                    mimic=ET.SubElement(axis,'mimic',joint=name.split('__')[0],axis='axis')
                    put(mimic,'multiplier','1')
        for b in node.findall('body'):walk(b,n,frame)
    walk(mj.find('worldbody/body'),None,np.zeros(3))
    for e in mj.findall('equality/connect'):
        j=ET.SubElement(model,'joint',type='ball',name=e.get('name'))
        put(j,'parent',e.get('body1'))
        put(j,'child',e.get('body2'))
        put(j,'pose',e.get('anchor')+' 0 0 0').set('relative_to',e.get('body1'))
    ET.indent(sdf,space='  ')
    ET.ElementTree(sdf).write(urdf.with_suffix('.sdf'),encoding='utf-8',xml_declaration=True)

