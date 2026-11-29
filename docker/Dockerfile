FROM repo.irsl.eiiris.tut.ac.jp/irsl_system_devel:24.04_jazzy

WORKDIR /

RUN <<EOF
python3 -m venv irsl_venv
source /irsl_venv/bin/activate
pip install 'smplx[all]'
EOF
