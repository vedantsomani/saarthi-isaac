"""Unreal Engine view for the Saarthi desktop simulator (display and input only).

The Python/C simulation core stays the single owner of aircraft state; Unreal receives
timestamped state over a local UDP link and draws it. Nothing rendered by Unreal feeds the
navigation stack (companion VO keeps using the deterministic headless Panda3D nav camera).
"""
