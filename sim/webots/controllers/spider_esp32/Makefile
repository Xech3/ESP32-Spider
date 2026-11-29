# Spideresp: src/main.cpp'yi simulasyon icin derler (Webots'un kendi derleyicisiyle).
CXX_SOURCES = spider_esp32.cpp konsol_win.cpp
CFLAGS = -O1 -pipe -Wno-unused-variable
INCLUDE = -Iarduino

null :=
space := $(null) $(null)
WEBOTS_HOME_PATH?=$(subst $(space),\ ,$(strip $(subst \,/,$(WEBOTS_HOME))))
include $(WEBOTS_HOME_PATH)/resources/Makefile.include
