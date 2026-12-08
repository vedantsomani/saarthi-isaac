"""Build an editor-only, full-scale Cesium globe. Does not run drone physics."""
import json
import os
import traceback

import unreal


def build():
    with open(os.environ["SAARTHI_EARTH_CONFIG"], encoding="utf-8") as f:
        cfg = json.load(f)
    if not hasattr(unreal, "CesiumGeoreference"):
        raise RuntimeError("Install CesiumForUnreal 2.31.0 for UE 5.8 in the project's Plugins folder")
    les = unreal.get_editor_subsystem(unreal.LevelEditorSubsystem)
    actors = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
    level = "/Game/Saarthi/Maps/Saarthi_Earth"
    world = unreal.EditorLoadingAndSavingUtils.new_blank_map(False)
    if world is None:
        raise RuntimeError("Could not create a clean Earth map")
    geo = unreal.CesiumGeoreference.get_default_georeference(world)
    world.get_world_settings().set_editor_property("enable_world_bounds_checks", False)
    geo.set_actor_label("Earth WGS84 — full scale")
    origin = cfg["origin"]
    geo.set_origin_longitude_latitude_height(unreal.Vector(origin["longitude_deg"], origin["latitude_deg"], origin.get("altitude_m", 0.)))
    geo.set_editor_property("scale", 100.)  # Percent, not unit scale: 100 = 1:1.
    tiles = actors.spawn_actor_from_class(unreal.Cesium3DTileset, unreal.Vector())
    tiles.set_editor_property("georeference", geo)
    tiles.set_editor_property("tileset_source", unreal.TilesetSource.FROM_ELLIPSOID)
    tiles.set_actor_label("WGS84 ellipsoid — terrain not loaded")
    tiles.tags = ["EARTH_ELLIPSOID"]
    tiles.set_editor_property("maximum_screen_space_error", 16.)
    tiles.set_editor_property("maximum_cached_bytes", 256 * 1024 * 1024)
    tiles.set_editor_property("show_credits_on_screen", True)
    tiles.set_editor_property("create_physics_meshes", False)  # Planning surface only.
    sun = actors.spawn_actor_from_class(unreal.CesiumSunSky, unreal.Vector())
    sun.set_actor_label("Georeferenced sunlight")
    sun.set_editor_property("time_zone", 5.5)
    sun.set_editor_property("solar_time", 12.)
    sun.set_editor_property("year", 2026)
    sun.set_editor_property("month", 3)
    sun.set_editor_property("day", 20)
    sun.update_sun()
    import saarthi_earth_editor as editor
    fallback = editor.add_component(tiles, unreal.CesiumTileMapServiceRasterOverlay)
    fallback.set_editor_property("url", "https://cesium.com/downloads/cesiumjs/releases/1.147/Build/Cesium/Assets/Textures/NaturalEarthII")
    fallback.set_editor_property("show_credits_on_screen", True)
    for z in cfg.get("denied", []):
        editor.create_zone(z["name"], z["center"], z["radius_m"])
    data = editor.configure_real_world(require_connection=False)
    pp = actors.spawn_actor_from_class(unreal.PostProcessVolume, unreal.Vector())
    pp.set_actor_label("Earth lighting and exposure")
    pp.set_editor_property("unbound", True)
    settings = pp.settings
    for key, value in (("override_auto_exposure_min_brightness", True), ("auto_exposure_min_brightness", -2.),
                       ("override_auto_exposure_max_brightness", True), ("auto_exposure_max_brightness", 16.),
                       ("override_motion_blur_amount", True), ("motion_blur_amount", 0.),
                       ("override_lumen_final_gather_quality", True), ("lumen_final_gather_quality", 1.)):
        settings.set_editor_property(key, value)
    pp.set_editor_property("settings", settings)
    editor.install()
    export_path = editor.export_scenario(os.path.join(os.path.dirname(os.environ["SAARTHI_RESULT"]), "native_export.json"))
    with open(export_path, encoding="utf-8") as stream:
        exported = json.load(stream)
    for expected, actual in zip(cfg.get("denied", []), exported["denied"]):
        if abs(expected["radius_m"] - actual["radius_m"]) > .001:
            raise RuntimeError("Native region radius export failed")
        for key in ("latitude_deg", "longitude_deg", "altitude_m"):
            if abs(expected["center"].get(key, 0.) - actual["center"][key]) > 1e-5:
                raise RuntimeError("Native region georeference export failed")
    unreal.EditorLevelLibrary.set_level_viewport_camera_info(unreal.Vector(0, 0, 200000000.), unreal.Rotator(-90, 0, 0))
    if not unreal.EditorLoadingAndSavingUtils.save_map(world, level):
        raise RuntimeError("Could not save the Earth map")
    unreal.EditorAssetLibrary.save_directory("/Game/Saarthi", only_if_is_dirty=True, recursive=True)
    probe = geo.transform_longitude_latitude_height_position_to_unreal(
        unreal.Vector(origin["longitude_deg"], origin["latitude_deg"], origin.get("altitude_m", 0.) + 1.))
    if abs(probe.length() - 100.) > .01:
        raise RuntimeError(f"Earth scale readback failed: one metre is {probe.length()} UE units")
    return {"ok": True, "level": level, "scale_percent": geo.get_editor_property("scale"), "one_metre_ue_units": probe.length(),
            "denial_regions": len(cfg.get("denied", [])),
            "terrain": "CESIUM_ION_CONFIGURED" if data["connection_configured"] else "WGS84_ELLIPSOID_ONLY",
            "fallback_imagery": "Natural Earth II (coarse, not photorealistic)",
            "flight_enabled": False, "cesium_version": "2.31.0", "native_editor": True,
            "data_layers": data, "native_region_export_checked": True}


try:
    result = build()
except Exception:
    result = {"ok": False, "error": traceback.format_exc()}
with open(os.environ["SAARTHI_RESULT"], "w", encoding="utf-8") as f:
    json.dump(result, f, indent=2)
unreal.SystemLibrary.quit_editor()
