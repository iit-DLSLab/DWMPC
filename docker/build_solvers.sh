#!/usr/bin/env bash
# Rebuild the acados-generated OCP solver libraries (front/back subsystems)
# against the acados installation in ACADOS_SOURCE_DIR, so that they match
# the acados build in the image instead of the binaries committed upstream.
# Sources as in the generated Makefile: the unused (Gauss-Newton) 33 MB
# *_phi_fun_jac_hess.c files are skipped.
set -euo pipefail
GEN_DIR="${1:?usage: build_solvers.sh <c_generated_code dir>}"
ACADOS_DIR="${ACADOS_SOURCE_DIR:?ACADOS_SOURCE_DIR not set}"
cd "${GEN_DIR}"
rm -f ./*.o ./*/*.o
for name in front back; do
    gcc -shared -fPIC -std=c99 -O3 \
        -I"${ACADOS_DIR}/include" -I"${ACADOS_DIR}/include/acados" \
        -I"${ACADOS_DIR}/include/blasfeo/include" -I"${ACADOS_DIR}/include/hpipm/include" \
        "${name}_model/${name}_dyn_disc_phi_fun.c" "${name}_model/${name}_dyn_disc_phi_fun_jac.c" \
        "${name}"_cost/*.c "${name}"_constraints/*.c \
        "acados_solver_${name}.c" \
        -L"${ACADOS_DIR}/lib" -lacados -lhpipm -lblasfeo -lm \
        -o "libacados_ocp_solver_${name}.so"
    echo "[build_solvers] built libacados_ocp_solver_${name}.so"
done
