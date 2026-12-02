# the 2023 Harley-Davidson Road Glide's Milwaukee-Eight 114; included by the Makefile
ENGINE_HEADERS += engines/harley_road_glide/harley_road_glide.hpp
MESHES += engines/harley_road_glide/road_glide.mesh engines/harley_road_glide/road_glide_131.mesh

# one run writes both the stock engine and the Screamin' Eagle 131 (--tuned yes); rebuilt when the
# builder, meshlib or the inline-4 mesh it takes parts from changes
engines/harley_road_glide/road_glide.mesh: engines/harley_road_glide/build_road_glide.py tools/meshlib.py engines/inline4_fit/engine.mesh
	python3 -I engines/harley_road_glide/build_road_glide.py

# written with the stock mesh; built on its own only when it is missing
engines/harley_road_glide/road_glide_131.mesh: engines/harley_road_glide/road_glide.mesh
	@test -f $@ -a $@ -nt $< || python3 -I engines/harley_road_glide/build_road_glide.py
