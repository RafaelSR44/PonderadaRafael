"""Permite rodar os testes direto do código-fonte: pytest src/cg_navegacao/test"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

PASTA_MAPAS = Path(__file__).resolve().parents[2] / 'cg' / 'maps'
