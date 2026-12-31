# Run as a script (cmake -P) from the deploy_web target, as in Assignment 3.
#   SRC_DIR:    root of the SteadyDrive source tree
#   MYAPPS_DIR: $HOME/ensc351/public/myApps
#
# NodeJS server -> myApps/steadydrive-server-copy/
#   node_modules/ is skipped: `npm install` is run on the target in the
#   copy folder, and we must not overwrite what it installed there.
file(MAKE_DIRECTORY "${MYAPPS_DIR}/steadydrive-server-copy")
file(COPY "${SRC_DIR}/steadydrive-server/"
     DESTINATION "${MYAPPS_DIR}/steadydrive-server-copy"
     PATTERN "node_modules" EXCLUDE)
