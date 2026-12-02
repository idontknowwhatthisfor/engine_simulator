# the Koenigsegg Agera R's 5.0 L twin-turbo flat-plane V8; included by the Makefile
ENGINE_HEADERS += engines/koenigsegg_agera_r/koenigsegg_agera_r.hpp
MESHES += engines/koenigsegg_agera_r/agera_r.mesh

engines/koenigsegg_agera_r/agera_r.mesh: engines/koenigsegg_agera_r/build_agera_r.py tools/meshlib.py engines/inline4_fit/engine.mesh
	python3 -I engines/koenigsegg_agera_r/build_agera_r.py
