import tds_data  # the data folder: a checkout's, or pip's pytinydiffsim_data
import argparse
_viewer_parser = argparse.ArgumentParser(description="OpenGL visualization example")
_vsync_options = _viewer_parser.add_mutually_exclusive_group()
_vsync_options.add_argument("--vsync", dest="vsync", action="store_true", default=None,
                            help="Enable display synchronization")
_vsync_options.add_argument("--no-vsync", dest="vsync", action="store_false",
                            help="Disable display synchronization")
_viewer_args = _viewer_parser.parse_args()

import pytinyopengl3 as p
import math, time

app = p.TinyOpenGL3App("title")
if _viewer_args.vsync is not None and not app.set_vsync(_viewer_args.vsync):
    raise RuntimeError("The renderer could not set the requested VSYNC mode")
app.renderer.init()
cam = p.TinyCamera()
cam.set_camera_distance(2.)
cam.set_camera_pitch(-20)
app.renderer.set_camera(cam)

pos = p.TinyVector3f(0.,0.,0.)
orn = p.TinyQuaternionf(0.,0.,0.,1.)
orn.set_euler_rpy(p.TinyVector3f(math.pi/2.0,0.,0.))

color = p.TinyVector3f(1.,1.,1.)

scaling = p.TinyVector3f(.1,0.1,0.1)
opacity = 0.4

app.renderer.write_transforms()

#bunny_file = "../../data/bunny.obj"
bunny_file = tds_data.data_path("cube.obj")

#bunny_file = "../../data/laikago/chassis.obj"



shapes = p.load_obj_shapes(app, bunny_file, pos, orn, scaling)
shape = shapes[0]

rebuild = True
cube_size = 0.1
for x in range (20):
  for y in range (20):
    for z in range (20):
      pos = p.TinyVector3f(x*cube_size,y*cube_size,z*cube_size)
      mesh = app.renderer.register_graphics_instance(shape, pos, orn, color, scaling, opacity, rebuild)


while not app.window.requested_exit():
  app.renderer.update_camera(2)
  dg = p.DrawGridData()
  dg.drawAxis = True
  app.draw_grid(dg)
  from_line=p.TinyVector3f(0,0,0)
  to_line=p.TinyVector3f(1,1,1)
  color=p.TinyVector3f(1,1,1)
  width=2
  app.renderer.draw_line(from_line,to_line,color,width)
  pos = p.TinyVector3f(0,0,math.sin(time.time())+1)
  app.renderer.write_single_instance_color_to_cpu(color, opacity, mesh)
  app.renderer.write_single_instance_transform_to_cpu(pos, orn,mesh)
  app.renderer.write_transforms()  
  app.renderer.render_scene()
  app.draw_text_3d("hi",1,1,1,1)
  app.swap_buffer()

