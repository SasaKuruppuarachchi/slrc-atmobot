"""Laser-cut sheet layout of the TRACKED bot plates (pure python 3, no deps).

usage: python3 cad/tools/tracked_fab.py
  -> cad/tracked_bot/fab/dxf/tracked_bot_cut_sheet.dxf   every plate x its quantity, nested on one sheet
     cad/tracked_bot/fab/cut_sheet.svg                    the same layout as a picture (docs, blog)
     cad/tracked_bot/fab/cut_list.json                    plate sizes, quantities, cut length, sheet use
The single-part DXFs (fab/dxf/<plate>.dxf) are written by build_tracked_bot.py from the same outlines.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import tracked_geom as G  # noqa: E402

OUT = os.path.join(os.path.dirname(HERE), "tracked_bot", "fab")
from fablib import cut_sheet  # noqa: E402

SHEET_W = 400.0


def main():
    cut_sheet(G.plates(), OUT, "tracked_bot_cut_sheet.dxf", sheet_w=SHEET_W)


if __name__ == "__main__":
    main()
