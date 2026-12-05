"""Laser-cut sheet layout of the AUTO bot plates (pure python 3, no deps).

usage: python3 cad/tools/auto_fab.py
  -> cad/auto_bot/fab/dxf/auto_bot_cut_sheet.dxf   every plate x its quantity, nested on one sheet
     cad/auto_bot/fab/cut_sheet.svg                the same layout as a picture
     cad/auto_bot/fab/cut_list.json                plate sizes, quantities, cut length, sheet use
The single-part DXFs (fab/dxf/<plate>.dxf) are written by build_auto_bot.py from the same outlines.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import auto_geom as G  # noqa: E402
from fablib import cut_sheet  # noqa: E402

OUT = os.path.join(os.path.dirname(HERE), "auto_bot", "fab")
SHEET_W = 400.0          # fits a 400 x 300 mm perspex sheet (cut list gives the height used)

if __name__ == "__main__":
    cut_sheet(G.plates(), OUT, "auto_bot_cut_sheet.dxf", sheet_w=SHEET_W)
