package com.lidarscan.app

import android.content.Context
import org.json.JSONObject

/**
 * All user-tunable values (persisted). The lidar mount geometry is expressed in the phone's
 * portrait camera frame: +X = right (as you look at the screen), +Y = up (towards the top of
 * the phone), forward = the direction the back camera looks.
 */
class ScanSettings(ctx: Context) {

    sealed class Field(val key: String, val label: String, val help: String)
    class Num(key: String, label: String, val def: Float, help: String = "") : Field(key, label, help)
    class Bool(key: String, label: String, val def: Boolean, help: String = "") : Field(key, label, help)
    class Text(key: String, label: String, val def: String, help: String = "") : Field(key, label, help)

    companion object {
        val FIELDS: List<Field> = listOf(
            Text("host", "Bridge host", "127.0.0.1", "127.0.0.1 over USB (adb reverse). Use the laptop's IP for Wi-Fi."),
            Num("port", "Bridge port", 5005f),
            Num("heightCm", "Lidar height above camera lens (cm)", 3.5f,
                "Vertical distance from the camera lens up to the lidar's scan plane (3–4 cm in your rig)."),
            Num("offsetXCm", "Lidar sideways offset (cm, + = right)", 0f,
                "Horizontal distance from the lens to the lidar's spin axis, seen from the screen side."),
            Num("offsetZCm", "Lidar forward offset (cm, + = in front of lens)", 0f),
            Num("yawDeg", "Lidar yaw (deg)", 0f,
                "Lidar angle reading that points where the camera looks. Tune until the pink live line sits on the object."),
            Num("pitchDeg", "Lidar tilt – pitch (deg, + = beam tilts up)", 0f,
                "Use tools/calibrate.py on a scan of a flat table/floor to measure this."),
            Num("rollDeg", "Lidar tilt – roll (deg, + = right side of beam up)", 0f),
            Bool("mirror", "Lidar mounted upside-down (mirror angles)", false),
            Bool("vertical", "Lidar scan plane vertical (lidar on its side)", false),
            Num("fovDeg", "Lidar angle window (deg, centred on camera view)", 100f,
                "Only lidar beams within this window in front of the camera are used. Blocks you/your hand behind it."),
            Num("minRangeM", "Min range (m)", 0.15f),
            Num("maxRangeM", "Max range (m)", 4.0f),
            Num("roiRadiusM", "Object radius around center (m)", 3.0f,
                "Points farther than this from the center are ignored. ~3 m for a real car, ~0.4 m for a toy car."),
            Num("voxelMm", "Voxel size (mm) – applies after Clear", 5f),
            Num("cellTarget", "New voxels needed per coverage cell", 150f,
                "Lower = coverage turns green sooner. Raise for a denser scan."),
            Num("delayMs", "Lidar delay compensation (ms)", 5f,
                "USB/serial latency of the lidar samples. Raise if surfaces look doubled when you move fast."),
            Bool("keyframes", "Save camera keyframes (JPEG + poses)", true),
            Num("kfDistCm", "Keyframe every … cm moved", 8f),
            Num("kfAngleDeg", "… or every … deg turned", 8f),
            Bool("video", "Record ARCore video (mp4) while scanning", false),
            Num("pointSize", "Point size (px)", 4f),
        )
    }

    private val prefs = ctx.getSharedPreferences("scan_settings", Context.MODE_PRIVATE)

    @Volatile
    private var cache: Map<String, Any> = load()

    private fun load(): Map<String, Any> = FIELDS.associate { f ->
        f.key to when (f) {
            is Num -> prefs.getFloat(f.key, f.def)
            is Bool -> prefs.getBoolean(f.key, f.def)
            is Text -> prefs.getString(f.key, f.def) ?: f.def
        }
    }

    fun get(k: String): Any = cache.getValue(k)
    fun num(k: String): Float = cache[k] as Float
    fun bool(k: String): Boolean = cache[k] as Boolean
    fun text(k: String): String = cache[k] as String

    fun save(values: Map<String, Any>) {
        val e = prefs.edit()
        for (f in FIELDS) {
            val v = values[f.key] ?: continue
            when (f) {
                is Num -> e.putFloat(f.key, v as Float)
                is Bool -> e.putBoolean(f.key, v as Boolean)
                is Text -> e.putString(f.key, v as String)
            }
        }
        e.apply()
        cache = FIELDS.associate { it.key to (values[it.key] ?: cache.getValue(it.key)) }
    }

    val host get() = text("host")
    val port get() = num("port").toInt()

    fun toJson(): JSONObject = JSONObject().also { o -> cache.forEach { (k, v) -> o.put(k, v) } }
}
