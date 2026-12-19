package com.lidarscan.app

import android.graphics.Color
import android.media.Image
import com.google.ar.core.CameraIntrinsics
import com.google.ar.core.Pose
import org.json.JSONArray
import org.json.JSONObject
import java.io.File
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.concurrent.ConcurrentLinkedQueue
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Fuses lidar revolutions with ARCore poses into a world-space point cloud.
 * Everything here runs on the GL thread except the file writing done by [ScanSession.io].
 *
 * Coverage model: the space around the object center is split into 24 azimuth sectors x 3
 * elevation tiers (low / mid / high, judged from where the PHONE is). Every new voxel the lidar
 * adds is credited to the cell the phone was in, so a cell turns green once you have scanned
 * enough new surface from that viewpoint.
 */
class ScanEngine(private val settings: ScanSettings, private val baseDir: File) {

    companion object {
        const val AZ = 24
        const val EL = 3
        const val MAX_RAW = 8_000_000
        const val LIVE_MAX = 2048
        val TIER_LIMITS_DEG = floatArrayOf(10f, 35f)   // low < 10 deg <= mid < 35 deg <= high
    }

    // every accepted lidar point (for export)
    private var rawXYZ = FloatArray(3 * 262_144)
    private var rawRGB = IntArray(262_144)
    var rawCount = 0; private set

    // one point per voxel (for display + coverage)
    private val voxels = LongHashSet()
    var dispXYZ = FloatArray(3 * 131_072); private set
    var dispRGB = IntArray(131_072); private set
    private var dispDev = FloatArray(3 * 131_072)   // phone position when the voxel was first seen
    var dispCount = 0; private set
    var generation = 0; private set
    private var voxelSize = max(0.001f, settings.num("voxelMm") / 1000f)

    // latest revolution in world space (pink line)
    val live = FloatArray(3 * LIVE_MAX)
    var liveCount = 0; private set

    val cells = IntArray(AZ * EL)
    var center: FloatArray? = null; private set
    var floorY: Float? = null

    var recording = false; private set
    var session: ScanSession? = null; private set
    var scansUsed = 0L; private set
    var scansDropped = 0L; private set

    // points captured outside the camera's view get coloured later, when the camera sees them
    // (with an ARCore-depth occlusion test). Uncoloured points carry alpha 0 in their colour.
    private val pendRaw = IntList()
    private val pendDisp = IntList()
    private var curRaw = 0
    private var curDisp = 0
    val dirtyDisp = IntList()
    val uncolored get() = pendDisp.size
    fun hasPending() = pendRaw.size > 0 || pendDisp.size > 0

    private var lastKfPose: Pose? = null
    private var lastKfTime = 0L
    private val pin = FloatArray(3)
    private val pw = FloatArray(3)

    // ------------------------------------------------------------------ lifecycle

    /** Returns true when a new session folder was created. */
    fun startRecording(): Boolean {
        var created = false
        if (session == null) {
            val name = "scan_" + SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date())
            session = ScanSession(File(baseDir, name))
            created = true
        }
        recording = true
        return created
    }

    fun pauseRecording() {
        recording = false
        session?.flushRaw()
    }

    fun clear() {
        recording = false
        session?.close()
        session = null
        rawCount = 0
        dispCount = 0
        voxels.clear()
        cells.fill(0)
        pendRaw.clear(); pendDisp.clear(); dirtyDisp.clear(); curRaw = 0; curDisp = 0
        liveCount = 0
        lastKfPose = null
        voxelSize = max(0.001f, settings.num("voxelMm") / 1000f)
        generation++
    }

    fun setCenter(p: FloatArray) {
        center = p.copyOf()
        recomputeCoverage()
    }

    // ------------------------------------------------------------------ lidar fusion

    fun drain(queue: ConcurrentLinkedQueue<LidarScan>, hist: PoseHistory, sampler: ColorSampler?) {
        val delay = (settings.num("delayMs") * 1e6f).toLong()
        while (true) {
            val s = queue.peek() ?: break
            val t0 = s.tStartNs - delay
            val t1 = s.tEndNs - delay
            if (t1 > hist.latestTime()) {
                // wait for a newer camera pose, unless the pose stream has stopped (tracking lost)
                if (System.nanoTime() - t1 > 1_000_000_000L) { queue.poll(); scansDropped++; continue }
                break
            }
            queue.poll()
            if (t0 < hist.oldestTime()) { scansDropped++; continue }
            process(s, t0, t1, hist, sampler)
        }
    }

    private fun process(s: LidarScan, t0: Long, t1: Long, hist: PoseHistory, sampler: ColorSampler?) {
        val half = settings.num("fovDeg") / 2f
        val minR = settings.num("minRangeM")
        val maxR = settings.num("maxRangeM")
        val yaw = settings.num("yawDeg")
        val mirror = settings.bool("mirror")
        val vertical = settings.bool("vertical")
        val ox = settings.num("offsetXCm") / 100f
        val oy = settings.num("heightCm") / 100f
        val oz = -settings.num("offsetZCm") / 100f      // forward is -Z in camera space
        // mount tilt: R = Rz(roll) * Rx(pitch). pitch + = beam tilts up, roll + = right side of beam up
        val pr = Math.toRadians(settings.num("pitchDeg").toDouble())
        val rr = Math.toRadians(settings.num("rollDeg").toDouble())
        val cp = cos(pr).toFloat(); val sp = sin(pr).toFloat(); val cr = cos(rr).toFloat(); val sr = sin(rr).toFloat()
        val m00 = cr; val m01 = -sr * cp; val m02 = sr * sp
        val m10 = sr; val m11 = cr * cp; val m12 = -cr * sp
        val m20 = 0f; val m21 = sp; val m22 = cp
        val roi = settings.num("roiRadiusM")
        val c = center
        val ses = if (recording) session else null
        val n = s.n
        val span = t1 - t0
        var lc = 0
        for (i in 0 until n) {
            val d = s.distM[i]
            if (d <= 0f) continue
            val t = if (n > 1) t0 + span * i / (n - 1) else t1
            val pose = hist.at(t) ?: continue
            ses?.writeRaw(t, s.angleDeg[i], d, s.quality[i], pose)
            if (d < minR || d > maxR) continue
            var a = s.angleDeg[i]
            if (mirror) a = -a
            a += yaw
            a = ((a + 180f) % 360f + 360f) % 360f - 180f
            if (abs(a) > half) continue
            val r = Math.toRadians(a.toDouble())
            val side = (sin(r) * d).toFloat()
            val fwd = (cos(r) * d).toFloat()
            val lx = if (!vertical) side else 0f
            val ly = if (!vertical) 0f else side
            val lz = -fwd
            pin[0] = m00 * lx + m01 * ly + m02 * lz + ox
            pin[1] = m10 * lx + m11 * ly + m12 * lz + oy
            pin[2] = m20 * lx + m21 * ly + m22 * lz + oz
            pose.transformPoint(pin, 0, pw, 0)
            if (lc < LIVE_MAX) {
                live[lc * 3] = pw[0]; live[lc * 3 + 1] = pw[1]; live[lc * 3 + 2] = pw[2]
                lc++
            }
            if (ses == null) continue
            if (c != null) {
                val dx = pw[0] - c[0]; val dy = pw[1] - c[1]; val dz = pw[2] - c[2]
                if (dx * dx + dy * dy + dz * dz > roi * roi) continue
            }
            var col = sampler?.sample(pw, 0) ?: 0
            val colored = col != 0
            if (!colored) col = heightColor(pw[1]) and 0x00FFFFFF
            addPoint(col, colored, pose)
        }
        liveCount = lc
        scansUsed++
    }

    /** Give uncoloured points a camera colour once they are visible and not occluded. */
    fun recolor(s: ColorSampler) {
        if (!s.hasDepth) return
        curRaw = recolorPass(s, pendRaw, curRaw, rawXYZ, rawRGB, null, 3000)
        curDisp = recolorPass(s, pendDisp, curDisp, dispXYZ, dispRGB, dirtyDisp, 1500)
    }

    private fun recolorPass(s: ColorSampler, list: IntList, cursor: Int, xyz: FloatArray, rgb: IntArray,
                            dirty: IntList?, budget: Int): Int {
        var cur = cursor
        var n = 0
        while (n < budget && list.size > 0) {
            if (cur >= list.size) cur = 0
            val idx = list[cur]
            val c = s.sampleVisible(xyz, idx * 3)
            if (c != 0) {
                rgb[idx] = c
                list.removeAtSwap(cur)
                dirty?.add(idx)
            } else {
                cur++
            }
            n++
        }
        return cur
    }

    private fun addPoint(col: Int, colored: Boolean, pose: Pose) {
        if (rawCount < MAX_RAW) {
            if (rawCount >= rawRGB.size) {
                val cap = min(MAX_RAW, rawRGB.size * 2)
                rawXYZ = rawXYZ.copyOf(cap * 3); rawRGB = rawRGB.copyOf(cap)
            }
            rawXYZ[rawCount * 3] = pw[0]; rawXYZ[rawCount * 3 + 1] = pw[1]; rawXYZ[rawCount * 3 + 2] = pw[2]
            rawRGB[rawCount] = col
            if (!colored) pendRaw.add(rawCount)
            rawCount++
        }
        val vs = voxelSize
        val key = voxelKey(floor(pw[0] / vs).toInt(), floor(pw[1] / vs).toInt(), floor(pw[2] / vs).toInt())
        if (!voxels.add(key)) return
        if (dispCount >= dispRGB.size) {
            val cap = dispRGB.size * 2
            dispXYZ = dispXYZ.copyOf(cap * 3); dispRGB = dispRGB.copyOf(cap); dispDev = dispDev.copyOf(cap * 3)
        }
        val k = dispCount * 3
        dispXYZ[k] = pw[0]; dispXYZ[k + 1] = pw[1]; dispXYZ[k + 2] = pw[2]
        dispDev[k] = pose.tx(); dispDev[k + 1] = pose.ty(); dispDev[k + 2] = pose.tz()
        dispRGB[dispCount] = col
        if (!colored) pendDisp.add(dispCount)
        dispCount++
        center?.let { cells[cellIndex(pose.tx() - it[0], pose.ty() - it[1], pose.tz() - it[2])]++ }
    }

    private fun voxelKey(x: Int, y: Int, z: Int): Long =
        ((x + 0x100000).toLong() and 0x1FFFFFL shl 42) or
            ((y + 0x100000).toLong() and 0x1FFFFFL shl 21) or
            ((z + 0x100000).toLong() and 0x1FFFFFL)

    private fun heightColor(y: Float): Int {
        val base = floorY ?: (center?.get(1)?.minus(1f) ?: -1.5f)
        val h = ((y - base) / 2f).coerceIn(0f, 1f)
        return Color.HSVToColor(floatArrayOf(240f * (1f - h), 0.8f, 0.95f))
    }

    // ------------------------------------------------------------------ coverage

    /** Cell index for a phone offset (dx,dy,dz) from the object center. Azimuth is the angle on a
     *  top-down map with +X right and +Z down, i.e. canvas angles (clockwise from 3 o'clock). */
    fun cellIndex(dx: Float, dy: Float, dz: Float): Int {
        var phi = atan2(dz, dx)
        if (phi < 0f) phi += (2 * PI).toFloat()
        val az = min(AZ - 1, (phi / (2 * PI) * AZ).toInt())
        val el = Math.toDegrees(atan2(dy, hypot(dx, dz)).toDouble())
        val tier = when {
            el < TIER_LIMITS_DEG[0] -> 0
            el < TIER_LIMITS_DEG[1] -> 1
            else -> 2
        }
        return tier * AZ + az
    }

    private fun recomputeCoverage() {
        cells.fill(0)
        val c = center ?: return
        val roi2 = settings.num("roiRadiusM").let { it * it }
        for (i in 0 until dispCount) {
            val k = i * 3
            val dx = dispXYZ[k] - c[0]; val dy = dispXYZ[k + 1] - c[1]; val dz = dispXYZ[k + 2] - c[2]
            if (dx * dx + dy * dy + dz * dz > roi2) continue
            cells[cellIndex(dispDev[k] - c[0], dispDev[k + 1] - c[1], dispDev[k + 2] - c[2])]++
        }
    }

    /** [total, low, mid, high] in 0..1 */
    fun coverage(): FloatArray {
        val tgt = max(1f, settings.num("cellTarget"))
        val tiers = FloatArray(EL)
        for (t in 0 until EL) {
            var s = 0f
            for (a in 0 until AZ) s += min(1f, cells[t * AZ + a] / tgt)
            tiers[t] = s / AZ
        }
        return floatArrayOf(tiers.sum() / EL, tiers[0], tiers[1], tiers[2])
    }

    // ------------------------------------------------------------------ keyframes

    fun maybeKeyframe(image: Image, sensorPose: Pose, intr: CameraIntrinsics, tNs: Long) {
        val ses = session ?: return
        if (!recording || !settings.bool("keyframes")) return
        val now = System.nanoTime()
        if (now - lastKfTime < 150_000_000L) return
        lastKfPose?.let { last ->
            val dx = sensorPose.tx() - last.tx(); val dy = sensorPose.ty() - last.ty(); val dz = sensorPose.tz() - last.tz()
            val dist = sqrt(dx * dx + dy * dy + dz * dz) * 100f
            val dot = abs(sensorPose.qx() * last.qx() + sensorPose.qy() * last.qy() +
                sensorPose.qz() * last.qz() + sensorPose.qw() * last.qw()).coerceAtMost(1f)
            val ang = Math.toDegrees(2.0 * acos(dot.toDouble())).toFloat()
            if (dist < settings.num("kfDistCm") && ang < settings.num("kfAngleDeg")) return
        }
        if (ses.saveKeyframe(image, sensorPose, intr, tNs)) {
            lastKfPose = sensorPose
            lastKfTime = now
        }
    }

    // ------------------------------------------------------------------ export

    fun save(onDone: (String) -> Unit) {
        val ses = session ?: return onDone("Nothing to save yet – press ● Scan first")
        ses.flushRaw()
        val raw = rawXYZ.copyOf(rawCount * 3)
        val rawC = rawRGB.copyOf(rawCount)
        val vox = dispXYZ.copyOf(dispCount * 3)
        val voxC = dispRGB.copyOf(dispCount)
        val frames = JSONArray(ses.frames.toList())
        val intr = ses.intrinsics?.let { JSONObject(it.toString()) }
        val cov = coverage()
        val meta = JSONObject()
            .put("created", Date().toString())
            .put("settings", settings.toJson())
            .put("center", center?.let { JSONArray(it.map { v -> v.toDouble() }) })
            .put("floor_y", floorY?.toDouble())
            .put("points_raw", rawCount)
            .put("points_voxel", dispCount)
            .put("keyframes", ses.kfCount)
            .put("coverage", JSONObject().put("total", cov[0].toDouble()).put("low", cov[1].toDouble())
                .put("mid", cov[2].toDouble()).put("high", cov[3].toDouble()))
            .put("coverage_cells", JSONArray(cells.toList()))
            .put("lidar_raw_format", "little-endian records of 48 bytes: i64 t_ns, f32 angle_deg, f32 dist_m, " +
                "f32 quality, f32 tx,ty,tz, f32 qx,qy,qz,qw (phone display-oriented camera pose, ARCore world)")
        ses.io.execute {
            try {
                PlyWriter.write(File(ses.dir, "cloud.ply"), raw, rawC, rawC.size)
                PlyWriter.write(File(ses.dir, "cloud_voxels.ply"), vox, voxC, voxC.size)
                if (intr != null) {
                    intr.put("ply_file_path", "cloud_voxels.ply")
                    intr.put("frames", frames)
                    File(ses.dir, "transforms.json").writeText(intr.toString(2))
                }
                File(ses.dir, "session.json").writeText(meta.toString(2))
                onDone(ses.dir.absolutePath)
            } catch (e: Exception) {
                onDone("Save failed: ${e.message}")
            }
        }
    }
}

class IntList(cap: Int = 4096) {
    private var a = IntArray(cap)
    var size = 0; private set
    fun add(v: Int) { if (size == a.size) a = a.copyOf(size * 2); a[size++] = v }
    operator fun get(i: Int) = a[i]
    fun removeAtSwap(i: Int) { a[i] = a[--size] }
    fun clear() { size = 0 }
}

/** Minimal open-addressing set of longs (voxel keys) – far lighter than HashSet<Long>. */
class LongHashSet(initialCapacity: Int = 1 shl 16) {
    private var keys = LongArray(initialCapacity)
    private var used = BooleanArray(initialCapacity)
    private var mask = initialCapacity - 1
    var size = 0; private set

    private fun slot(k: Long): Int {
        var h = k * -0x61c8864680b583ebL
        h = h xor (h ushr 31)
        return h.toInt() and mask
    }

    /** @return true if the key was not present */
    fun add(k: Long): Boolean {
        if ((size + 1) * 2 > keys.size) grow()
        var i = slot(k)
        while (used[i]) {
            if (keys[i] == k) return false
            i = (i + 1) and mask
        }
        used[i] = true
        keys[i] = k
        size++
        return true
    }

    fun clear() {
        used.fill(false)
        size = 0
    }

    private fun grow() {
        val oldK = keys
        val oldU = used
        keys = LongArray(oldK.size * 2)
        used = BooleanArray(oldK.size * 2)
        mask = keys.size - 1
        size = 0
        for (i in oldK.indices) if (oldU[i]) add(oldK[i])
    }
}
