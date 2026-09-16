"""Loaded by FreeCAD in both console and GUI mode.

Deliberately empty of side effects: the workbench's real setup lives in
``InitGui.py``, which FreeCAD only runs when there is a GUI. Doing anything here
would also run it in ``freecadcmd``, where there is no toolbar to add to.
"""
