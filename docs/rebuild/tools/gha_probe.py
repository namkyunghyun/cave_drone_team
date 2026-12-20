"""민감한 두 시드만 날려 기존 윈도우 결과와 같은지 본다: python gha_probe.py <번호>"""
import sys
import gha
gha.OUT.mkdir(exist_ok=True); gha.same_machine(sys.argv[1])
