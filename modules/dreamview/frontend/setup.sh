# link map_data to dist/assets
SYMLINK=/jmc_auto/modules/dreamview/frontend/dist/assets/map_data
if [ ! -e ${SYMLINK} ] ; then
    ln -sf /jmc_auto/modules/map/data $SYMLINK
fi

# generate protobuf bundles
./gen_pbjs.sh
