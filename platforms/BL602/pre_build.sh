# This script will be called just before starting build process for BL602
# It allows you to make changes to the SDK, for example..
# For example, you can use changed files in the SDK for the automated build during the checks for a PR without changing the SDK itself:
# So your PR needs a modified define in the SDK, for example ? This script can make this change directly before the build.
#
#
# As an example you will find a script below which will copy all content of the "override"
# directory to the corresponding location in the SDK
#
#DIRNAME=$(dirname $0);
#echo "PREBUILD script! Executed from $DIRNAME!"
# allow whitespace in file or path, so take only newline as seperator
#OFS=$IFS
#IFS='
#'
#for X in $(find platforms/BL602/override/ -type f);do
#	# script is executed from main app directory, so take found file and path as source
#	S=${X};
#	# destination is path stripped from path to override
#	# so inside "override" we have the full path to the file
#	# starting with "sdk/OpenBL602/..."
#	D=${X#platforms/BL602/override/};
#	# if file is present, we replace it, otherwise file is added ...
#	[ -e $D ] && echo "PREBUILD: replacing file\n\t$D\n\twith file\n\t$S" || echo "PREBUILD: adding file\n\t$S\n\tas\n\t$D"
#	cp $S $D;
#done
## restore IFS to whatever it was before ...
#IFS=$OFS
# you can also use all other commands to change files, like
# sed -i "s/#define FOO bar/#define FOO baz/" sdk/OpenBL602/components/bl602/bl602_std/file_to_change.c
# or, let's assume you made a local change to your SDK
# and make a diff from that change (inside sdk/OpenBL602/)
# git diff > ../../platforms/BL602/my_change.diff
# ( or make the diff and copy this file to platforms/BL602)
#
# and then in pre_build.sh you apply this patch with:
#
# patch -p 1 -d sdk/OpenBL602 < platforms/BL602/my_change.diff

LWIP_MK="sdk/OpenBL602/components/network/lwip/bouffalo.mk"

if [ -f "$LWIP_MK" ]; then
	if grep -q 'src/apps/mdns' "$LWIP_MK"; then
		echo "PREBUILD BL602: lwIP mdns source already enabled"
	else
		echo "PREBUILD BL602: enabling lwIP mdns source"
		sed -i 's@src/apps/mqtt@src/apps/mqtt src/apps/mdns@' "$LWIP_MK"
	fi
else
	echo "PREBUILD BL602: WARN lwip component makefile not found: $LWIP_MK"
fi

# BLE remote variant: the SDK app is built without BLE by default. These edits only take effect
# when make is called with OBK_VARIANT=11, other variants still build exactly as before.
BL602_APP="sdk/OpenBL602/customer_app/bl602_sharedApp"
if grep -q 'OBK_BLE_REMOTE' "$BL602_APP/Makefile"; then
	echo "PREBUILD BL602: BLE variant support already present"
else
	echo "PREBUILD BL602: adding BLE variant support"
	sed -i 's@^CONFIG_BT:=0@ifeq ($(OBK_VARIANT),11)\
CONFIG_BT:=1\
CONFIG_BLECONTROLLER_LIB:=m0s1s\
CONFIG_BT_STACK_CLI:=0\
CONFIG_BLE_STACK_DBG_PRINT:=0\
CONFIG_BT_GATT_CLIENT:=0\
else\
CONFIG_BT:=0\
endif@' "$BL602_APP/proj_config.mk"
	sed -i 's@^include $(BL60X_SDK_PATH)/make_scripts_riscv/project.mk@# OBK_BLE_REMOTE\
ifeq ($(CONFIG_BT),1)\
INCLUDE_COMPONENTS += blecontroller_602_$(CONFIG_BLECONTROLLER_LIB) blestack\
endif\
&@' "$BL602_APP/Makefile"
fi
