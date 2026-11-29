# the Nissan Skyline GT-R (R34)'s RB26DETT twin-turbo inline-6; included by the Makefile
ENGINE_HEADERS += engines/nissan_rb26/nissan_rb26.hpp
MESHES += engines/nissan_rb26/rb26.mesh

engines/nissan_rb26/rb26.mesh: engines/nissan_rb26/build_rb26.py tools/meshlib.py engines/inline4_fit/engine.mesh
	python3 -I engines/nissan_rb26/build_rb26.py
