# sos-ik (Maric, Giamou, Khoubyarian, Petrovic, Kelly, ICRA 2020) under GNU Octave.
# Upstream is MATLAB R2018b code; this image runs it on GNU Octave 9.4 with
#  - Sparse_BSOS (tweisser/Sparse_BSOS, pinned) + its modified SDPT3, mex files built with mkoctfile,
#  - the repo's replacement_files/{sdpt3.m,csol.m} copied in as the README requires,
#  - docker/octave_shims/{fmincon,optimoptions,digits}.m (fmincon replaced by Octave's sqp; digits no-op).
#
# Build:  docker build -t osrr/utiasstars__sos-ik:demo .
# Run 2D: docker run --rm --name osrr_sosik -e NVIDIA_VISIBLE_DEVICES=void --cpus=3 osrr/utiasstars__sos-ik:demo
# Run 3D: docker run --rm --name osrr_sosik -e NVIDIA_VISIBLE_DEVICES=void --cpus=3 -e DEMO_DIM=3 -e DEMO_N=5 osrr/utiasstars__sos-ik:demo
# Env: DEMO_DIM=2|3 (default 2), DEMO_N problems (default 20; the paper uses 1000 for 2D and 100 for 3D).
# Prints "[demo] RESULT: PASS" if SOS-IK reaches >= 80 % of the goals within 1e-2.
FROM gnuoctave/octave:9.4.0

ARG SBSOS_COMMIT=7344fc6
RUN git clone https://github.com/tweisser/Sparse_BSOS.git /opt/Sparse_BSOS \
 && cd /opt/Sparse_BSOS && git checkout ${SBSOS_COMMIT} && rm -rf .git test_suite

COPY . /opt/sos-ik

# README: replace sdpt3.m and certificates/auxfun/csol.m with the repo's versions
RUN cp /opt/sos-ik/replacement_files/sdpt3.m /opt/Sparse_BSOS/SDPT3-4.0_modified_by_KCT/sdpt3.m \
 && cp /opt/sos-ik/replacement_files/csol.m /opt/Sparse_BSOS/certificates/auxfun/csol.m

# Build SDPT3 mex files for Octave (Octave has no MATLAB <matrix.h>: stub that includes mex.h and sets MX_API_VER
# so the sources use Octave's 64-bit mwIndex/mwSize instead of typedef int); mexsmat.c calls
# mexCallMATLAB(..., "+"), which Octave's feval does not know: use "plus".
RUN mkdir -p /opt/mexcompat && printf '#include "mex.h"\n#ifndef MX_API_VER\n#define MX_API_VER 0x07030000\n#endif\n' > /opt/mexcompat/matrix.h \
 && cd /opt/Sparse_BSOS/SDPT3-4.0_modified_by_KCT/Solver/Mexfun \
 && sed -i 's/mexCallMATLAB(1, &plhs\[0\],2, rhs, "+")/mexCallMATLAB(1, \&plhs[0],2, rhs, "plus")/' mexsmat.c \
 && grep -q '"plus"' mexsmat.c \
 && for f in mexProd2 mexProd2nz mexinprod mexmat mexsmat mexsvec mexschur mexqops mexexpand \
             mexskron mexnnz mexschurfun mexMatvec mextriang mextriangsp; do \
      mkoctfile --mex -O2 -I/opt/mexcompat $f.c || exit 1; done \
 && ls *.mex

ENV SOSIK_ROOT=/opt/sos-ik SBSOS_ROOT=/opt/Sparse_BSOS
WORKDIR /opt/sos-ik
CMD ["octave-cli", "--no-gui", "--norc", "/opt/sos-ik/docker/run_demo.m"]
