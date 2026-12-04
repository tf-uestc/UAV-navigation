"""Procedural static Gazebo backpack with rounded body, pocket, zips, straps and carry handle."""
from xml.etree import ElementTree as ET
from make_world import board, furniture


def oval(link,name,xyz,radii,color):
    # A single low-poly mesh can be scaled to ellipsoids in Gazebo Classic.
    from pathlib import Path
    mesh=Path(__file__).with_name("backpack-unit.dae").resolve().as_uri()
    part=ET.SubElement(link,"visual",name=name)
    ET.SubElement(part,"pose").text=" ".join(map(str,xyz))+" 0 0 0"
    shape=ET.SubElement(ET.SubElement(part,"geometry"),"mesh")
    ET.SubElement(shape,"uri").text=mesh
    ET.SubElement(shape,"scale").text=" ".join(map(str,radii))
    material=ET.SubElement(part,"material")
    ET.SubElement(material,"ambient").text=color+" 1"
    ET.SubElement(material,"diffuse").text=color+" 1"


def chair(world,x,y):
    link=furniture(world,"target_chair",x,y)
    board(link,"seat",(0,0,.52),(.60,.61,.08),".48 .30 .17")
    board(link,"back",(.26,0,.87),(.075,.58,.65),".48 .30 .17")
    for i,(dx,dy) in enumerate([(-.23,-.23),(-.23,.23),(.23,-.23),(.23,.23)]):
        board(link,"leg%d"%i,(dx,dy,.25),(.065,.065,.50),".34 .24 .16")


def bag(world,name,x,y,base,color="red"):
    link=furniture(world,name,x,y)
    shell,pocket={"red":(".75 .035 .045",".62 .025 .030"),
                  "blue":(".025 .14 .76",".02 .09 .56")}[color]
    # Backpack front faces the doorway at negative X. Z origin is support top.
    oval(link,"shell",(0,0,base+.25),(.16,.225,.25),shell)
    oval(link,"front_pocket",(-.135,0,base+.17),(.078,.17,.12),pocket)
    board(link,"pocket_zip",(-.185,0,base+.22),(.02,.24,.012),".12 .13 .14")
    board(link,"zip_pull",(-.194,-.085,base+.197),(.018,.013,.042),".65 .63 .58")
    for i,y0 in enumerate((-.12,.12)):
        oval(link,"strap%d"%i,(.135,y0,base+.255),(.048,.031,.165),".16 .12 .13")
    for i,y0 in enumerate((-.053,.053)):
        board(link,"handle%d"%i,(0,y0,base+.49),(.028,.026,.08),".12 .12 .12")
    board(link,"handle_top",(0,0,base+.525),(.028,.12,.022),".12 .12 .12")
    collision=ET.SubElement(link,"collision",name="body_collision")
    ET.SubElement(collision,"pose").text="0 0 %s 0 0 0"%(base+.24)
    geom=ET.SubElement(ET.SubElement(collision,"geometry"),"box")
    ET.SubElement(geom,"size").text=".30 .40 .48"


def replace_rods(world,layout,mirror):
    side=-1 if mirror else 1
    for name in ("rod_shelf","rod_table"):
        model=world.find("model[@name='%s']"%name)
        if model is not None:
            world.remove(model)
    x,y=layout["target_x"],1+side*layout["target_y"]
    chair(world,x,y)
    bag(world,"red_backpack_chair",x,y,.56)
    bag(world,"red_backpack_floor",x,1-side*layout["target_y"],0.)

