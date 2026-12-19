package com.lidarscan.app

import android.graphics.ImageFormat
import android.graphics.Rect
import android.graphics.YuvImage
import android.media.Image
import com.google.ar.core.CameraIntrinsics
import com.google.ar.core.Pose
import org.json.JSONArray
import org.json.JSONObject
import java.io.BufferedOutputStream
import java.io.File
import java.io.FileOutputStream
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.util.concurrent.Executors
import java.util.concurrent.atomic.AtomicInteger
import kotlin.math.abs
import kotlin.math.max

/**
 * One scan folder on the phone:
 *   lidar_raw.bin      every lidar sample + the phone pose at that instant (re-processable)
 *   images/frame_NNNNN.jpg  camera keyframes
 *   transforms.json    keyframe poses + intrinsics (nerfstudio / instant-ngp format)
 *   cloud.ply          all fused points, cloud_voxels.ply  one point per voxel
 *   arcore_session.mp4 (optional) ARCore recording: camera video + IMU
 */
class ScanSession(val dir: File) {
    val imagesDir = File(dir, "images").apply { mkdirs() }
    val io = Executors.newSingleThreadExecutor()
    private val pending = AtomicInteger(0)
    private val raw = BufferedOutputStream(FileOutputStream(File(dir, "lidar_raw.bin")), 1 shl 16)
    private val rec = ByteBuffer.allocate(48).order(ByteOrder.LITTLE_ENDIAN)
    private var closed = false

    val frames = ArrayList<JSONObject>()
    var intrinsics: JSONObject? = null; private set
    var kfCount = 0; private set

    fun writeRaw(t: Long, angleDeg: Float, distM: Float, q: Byte, p: Pose) {
        synchronized(raw) {
            if (closed) return
            rec.clear()
            rec.putLong(t).putFloat(angleDeg).putFloat(distM).putFloat((q.toInt() and 0xff).toFloat())
            rec.putFloat(p.tx()).putFloat(p.ty()).putFloat(p.tz())
            rec.putFloat(p.qx()).putFloat(p.qy()).putFloat(p.qz()).putFloat(p.qw())
            raw.write(rec.array(), 0, 48)
        }
    }

    fun flushRaw() {
        synchronized(raw) { if (!closed) raw.flush() }
    }

    fun close() {
        io.execute { synchronized(raw) { if (!closed) { raw.flush(); raw.close(); closed = true } } }
        io.shutdown()
    }

    /** Copies the camera image now and encodes the JPEG on the io thread. */
    fun saveKeyframe(image: Image, pose: Pose, intr: CameraIntrinsics, tNs: Long): Boolean {
        if (pending.get() > 6) return false
        val w = image.width
        val h = image.height
        val nv21 = yuvToNv21(image)
        if (intrinsics == null) {
            val f = intr.focalLength
            val pp = intr.principalPoint
            val dims = intr.imageDimensions
            val sx = w.toFloat() / dims[0]
            val sy = h.toFloat() / dims[1]
            intrinsics = JSONObject()
                .put("camera_model", "OPENCV")
                .put("fl_x", (f[0] * sx).toDouble()).put("fl_y", (f[1] * sy).toDouble())
                .put("cx", (pp[0] * sx).toDouble()).put("cy", (pp[1] * sy).toDouble())
                .put("w", w).put("h", h)
                .put("k1", 0).put("k2", 0).put("p1", 0).put("p2", 0)
        }
        kfCount++
        val name = "images/frame_%05d.jpg".format(kfCount)
        val m = FloatArray(16)
        pose.toMatrix(m, 0)                         // column-major camera-to-world (OpenGL axes)
        val rows = JSONArray()
        for (r in 0 until 4) {
            val row = JSONArray()
            for (c in 0 until 4) row.put(m[c * 4 + r].toDouble())
            rows.put(row)
        }
        frames.add(JSONObject().put("file_path", name).put("transform_matrix", rows).put("timestamp_ns", tNs))
        pending.incrementAndGet()
        io.execute {
            try {
                FileOutputStream(File(dir, name)).use {
                    YuvImage(nv21, ImageFormat.NV21, w, h, null).compressToJpeg(Rect(0, 0, w, h), 92, it)
                }
            } catch (_: Exception) {
            } finally {
                pending.decrementAndGet()
            }
        }
        return true
    }

    private fun yuvToNv21(img: Image): ByteArray {
        val w = img.width
        val h = img.height
        val out = ByteArray(w * h * 3 / 2)
        val yp = img.planes[0]
        val yb = yp.buffer.duplicate()
        var pos = 0
        if (yp.pixelStride == 1) {
            for (r in 0 until h) {
                yb.position(r * yp.rowStride)
                yb.get(out, pos, w)
                pos += w
            }
        } else {
            for (r in 0 until h) for (c in 0 until w) out[pos++] = yb.get(r * yp.rowStride + c * yp.pixelStride)
        }
        val up = img.planes[1]
        val vp = img.planes[2]
        val ub = up.buffer
        val vb = vp.buffer
        for (r in 0 until h / 2) {
            val ur = r * up.rowStride
            val vr = r * vp.rowStride
            for (c in 0 until w / 2) {
                out[pos++] = vb.get(vr + c * vp.pixelStride)
                out[pos++] = ub.get(ur + c * up.pixelStride)
            }
        }
        return out
    }
}

/** Samples the camera colour for a world point, from the CPU image of the current frame. */
class ColorSampler(image: Image, sensorPose: Pose, intr: CameraIntrinsics, depth: Image? = null) {
    private val inv = sensorPose.inverse()
    private val w = image.width
    private val h = image.height
    private val fx: Float
    private val fy: Float
    private val cx: Float
    private val cy: Float
    private val yb = image.planes[0].buffer
    private val yRow = image.planes[0].rowStride
    private val yPix = image.planes[0].pixelStride
    private val ub = image.planes[1].buffer
    private val uRow = image.planes[1].rowStride
    private val uPix = image.planes[1].pixelStride
    private val vb = image.planes[2].buffer
    private val vRow = image.planes[2].rowStride
    private val vPix = image.planes[2].pixelStride
    private val tmp = FloatArray(3)

    init {
        val f = intr.focalLength
        val pp = intr.principalPoint
        val dims = intr.imageDimensions
        val sx = w.toFloat() / dims[0]
        val sy = h.toFloat() / dims[1]
        fx = f[0] * sx; fy = f[1] * sy; cx = pp[0] * sx; cy = pp[1] * sy
    }

    // ARCore depth (uint16 mm along the optical axis), used as an occlusion test for late colouring.
    // Only trusted when it has the same aspect ratio as the CPU image (then a plain scale maps it).
    private val dBuf = depth?.planes?.get(0)?.buffer?.order(ByteOrder.nativeOrder())
    private val dRow = depth?.planes?.get(0)?.rowStride ?: 0
    private val dPix = depth?.planes?.get(0)?.pixelStride ?: 2
    private val dW = depth?.width ?: 0
    private val dH = depth?.height ?: 0
    val hasDepth = dBuf != null && dW > 0 && dH > 0 &&
        abs(dW.toFloat() / dH - w.toFloat() / h) < 0.02f * (w.toFloat() / h)

    /** ARGB colour, or 0 if the point is not visible in the image. */
    fun sample(xyz: FloatArray, off: Int): Int {
        inv.transformPoint(xyz, off, tmp, 0)
        val z = -tmp[2]
        if (z < 0.03f) return 0
        val u = (fx * tmp[0] / z + cx).toInt()
        val v = (cy - fy * tmp[1] / z).toInt()
        if (u < 0 || v < 0 || u >= w || v >= h) return 0
        return colorAt(u, v)
    }

    /** Like [sample] but also requires the ARCore depth at that pixel to agree (not occluded). */
    fun sampleVisible(xyz: FloatArray, off: Int): Int {
        val db = dBuf ?: return 0
        inv.transformPoint(xyz, off, tmp, 0)
        val z = -tmp[2]
        if (z < 0.1f || z > 6f) return 0
        val u = (fx * tmp[0] / z + cx).toInt()
        val v = (cy - fy * tmp[1] / z).toInt()
        if (u < 0 || v < 0 || u >= w || v >= h) return 0
        val du = (u.toLong() * dW / w).toInt()
        val dv = (v.toLong() * dH / h).toInt()
        val mm = db.getShort(dv * dRow + du * dPix).toInt() and 0xffff
        if (mm == 0) return 0
        if (abs(mm / 1000f - z) > max(0.06f, 0.04f * z)) return 0
        return colorAt(u, v)
    }

    private fun colorAt(u: Int, v: Int): Int {
        val y = (yb.get(v * yRow + u * yPix).toInt() and 0xff).toFloat()
        val cu = ((ub.get((v shr 1) * uRow + (u shr 1) * uPix).toInt() and 0xff) - 128).toFloat()
        val cv = ((vb.get((v shr 1) * vRow + (u shr 1) * vPix).toInt() and 0xff) - 128).toFloat()
        val r = (y + 1.402f * cv).toInt().coerceIn(0, 255)
        val g = (y - 0.344f * cu - 0.714f * cv).toInt().coerceIn(0, 255)
        val b = (y + 1.772f * cu).toInt().coerceIn(0, 255)
        return (0xFF shl 24) or (r shl 16) or (g shl 8) or b
    }
}

object PlyWriter {
    fun write(f: File, xyz: FloatArray, rgb: IntArray, n: Int) {
        BufferedOutputStream(FileOutputStream(f), 1 shl 16).use { os ->
            os.write(
                ("ply\nformat binary_little_endian 1.0\nelement vertex $n\n" +
                    "property float x\nproperty float y\nproperty float z\n" +
                    "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n").toByteArray()
            )
            val bb = ByteBuffer.allocate(15 * 4096).order(ByteOrder.LITTLE_ENDIAN)
            for (i in 0 until n) {
                if (bb.remaining() < 15) { os.write(bb.array(), 0, bb.position()); bb.clear() }
                bb.putFloat(xyz[i * 3]).putFloat(xyz[i * 3 + 1]).putFloat(xyz[i * 3 + 2])
                val c = rgb[i]
                bb.put((c shr 16).toByte()).put((c shr 8).toByte()).put(c.toByte())
            }
            os.write(bb.array(), 0, bb.position())
        }
    }
}
