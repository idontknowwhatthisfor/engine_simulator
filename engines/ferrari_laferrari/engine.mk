# the Ferrari LaFerrari's F140FE V12; included by the Makefile
ENGINE_HEADERS += engines/ferrari_laferrari/ferrari_laferrari.hpp
MESHES += engines/ferrari_laferrari/laferrari.mesh

engines/ferrari_laferrari/laferrari.mesh: engines/ferrari_laferrari/build_laferrari.py tools/meshlib.py engines/inline4_fit/engine.mesh
	python3 -I engines/ferrari_laferrari/build_laferrari.py
