package com.lidarscan.app

import android.Manifest
import android.app.Activity
import android.app.AlertDialog
import android.content.pm.PackageManager
import android.media.Image
import android.net.Uri
import android.opengl.GLES20
import android.opengl.GLSurfaceView
import android.opengl.Matrix
import android.os.Bundle
import android.os.SystemClock
import android.text.InputType
import android.view.MotionEvent
import android.widget.Button
import android.widget.CheckBox
import android.widget.EditText
import android.widget.LinearLayout
import android.widget.ScrollView
import android.widget.TextView
import android.widget.Toast
import com.google.ar.core.ArCoreApk
import com.google.ar.core.CameraConfig
import com.google.ar.core.CameraConfigFilter
import com.google.ar.core.Config
import com.google.ar.core.DepthPoint
import com.google.ar.core.Frame
import com.google.ar.core.Plane
import com.google.ar.core.Point
import com.google.ar.core.RecordingConfig
import com.google.ar.core.RecordingStatus
import com.google.ar.core.Session
import com.google.ar.core.TrackingState
import com.google.ar.core.exceptions.CameraNotAvailableException
import com.lidarscan.app.render.BackgroundRenderer
import com.lidarscan.app.render.ColorRenderer
import com.lidarscan.app.render.RingGeometry
import org.json.JSONObject
import java.io.File
import java.util.EnumSet
import java.util.concurrent.ConcurrentLinkedQueue
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.atan2
import kotlin.math.hypot
import kotlin.math.sqrt

class MainActivity : Activity(), GLSurfaceView.Renderer {

    private lateinit var settings: ScanSettings
    private lateinit var engine: ScanEngine
    private lateinit var netLidar: LidarClient
    private lateinit var usbLidar: UsbLidar
    /** a lidar plugged into the phone wins over the laptop bridge */
    private val lidar: LidarSource get() = if (usbLidar.attached) usbLidar else netLidar
    private lateinit var glView: GLSurfaceView
    private lateinit var hud: TextView
    private lateinit var hint: TextView
    private lateinit var coverageView: CoverageView
    private lateinit var btnScan: Button
    private lateinit var btnCenter: Button

    private var arSession: Session? = null
    private var installRequested = false
    private val history = PoseHistory()
    private val bg = BackgroundRenderer()
    private val gfx = ColorRenderer()
    private val ring = RingGeometry()

    @Volatile private var surfaceChanged = false
    private var vw = 1
    private var vh = 1
    @Volatile private var showCamera = true
    @Volatile private var centerTapMode = false
    private val taps = ConcurrentLinkedQueue<FloatArray>()

    private var lastFrameTs = 0L
    private var timebase = "?"
    private var frameCount = 0
    private var lastHud = 0L
    private var videoOn = false
    private var depthInfo = "-"
    private val proj = FloatArray(16)
    private val view = FloatArray(16)
    private val mvp = FloatArray(16)

    // ------------------------------------------------------------------ Android lifecycle

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_main)
        settings = ScanSettings(this)
        engine = ScanEngine(settings, File(getExternalFilesDir(null), "scans"))
        netLidar = LidarClient(settings)
        usbLidar = UsbLidar(this)

        hud = findViewById(R.id.hud)
        hint = findViewById(R.id.hint)
        coverageView = findViewById(R.id.coverage)
        btnScan = findViewById(R.id.btnScan)
        btnCenter = findViewById(R.id.btnCenter)

        glView = findViewById(R.id.gl)
        glView.preserveEGLContextOnPause = true
        glView.setEGLContextClientVersion(2)
        glView.setEGLConfigChooser(8, 8, 8, 8, 16, 0)
        glView.setRenderer(this)
        glView.renderMode = GLSurfaceView.RENDERMODE_CONTINUOUSLY
        glView.setOnTouchListener { v, ev ->
            if (ev.action == MotionEvent.ACTION_UP) {
                if (centerTapMode) taps.add(floatArrayOf(ev.x, ev.y))
                v.performClick()
            }
            true
        }

        btnScan.setOnClickListener {
            glView.queueEvent {
                if (engine.recording) {
                    engine.pauseRecording()
                } else {
                    val created = engine.startRecording()
                    if (created && settings.bool("video")) startVideo()
                }
                val rec = engine.recording
                runOnUiThread { btnScan.text = if (rec) "❚❚ Pause" else "● Scan" }
            }
        }
        btnCenter.setOnClickListener {
            centerTapMode = !centerTapMode
            btnCenter.setTextColor(if (centerTapMode) 0xFF66CCFF.toInt() else 0xFFFFFFFF.toInt())
        }
        findViewById<Button>(R.id.btnCloud).setOnClickListener {
            showCamera = !showCamera
            (it as Button).text = if (showCamera) "Cloud" else "Camera"
        }
        findViewById<Button>(R.id.btnSave).setOnClickListener {
            glView.queueEvent {
                engine.pauseRecording()
                stopVideo()
                runOnUiThread { btnScan.text = "● Scan" }
                engine.save { path -> runOnUiThread { toast("Saved: $path", true) } }
            }
        }
        findViewById<Button>(R.id.btnClear).setOnClickListener {
            AlertDialog.Builder(this)
                .setMessage("Clear the current scan? (files already saved stay on the phone)")
                .setPositiveButton("Clear") { _, _ ->
                    glView.queueEvent {
                        stopVideo()
                        engine.clear()
                        runOnUiThread { btnScan.text = "● Scan" }
                    }
                }
                .setNegativeButton("Cancel", null).show()
        }
        findViewById<Button>(R.id.btnSettings).setOnClickListener { showSettings() }
    }

    override fun onResume() {
        super.onResume()
        if (arSession == null) {
            try {
                if (ArCoreApk.getInstance().requestInstall(this, !installRequested) ==
                    ArCoreApk.InstallStatus.INSTALL_REQUESTED
                ) {
                    installRequested = true
                    return
                }
                if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
                    requestPermissions(arrayOf(Manifest.permission.CAMERA), 1)
                    return
                }
                arSession = createSession()
            } catch (e: Exception) {
                toast("ARCore unavailable: ${e.message}", true)
                return
            }
        }
        try {
            arSession?.resume()
        } catch (e: CameraNotAvailableException) {
            toast("Camera not available – restart the app", true)
            arSession = null
            return
        }
        glView.onResume()
        usbLidar.start()
        netLidar.start()
    }

    override fun onPause() {
        super.onPause()
        if (arSession != null) {
            glView.onPause()          // blocks until the GL thread is idle
            engine.pauseRecording()
            videoOn = false           // RecordingConfig uses autoStopOnPause
            arSession?.pause()
            btnScan.text = "● Scan"
        }
        usbLidar.stop()
        netLidar.stop()
    }

    override fun onDestroy() {
        super.onDestroy()
        engine.session?.close()
        arSession?.close()
        arSession = null
    }

    override fun onRequestPermissionsResult(requestCode: Int, permissions: Array<out String>, results: IntArray) {
        super.onRequestPermissionsResult(requestCode, permissions, results)
        if (results.isEmpty() || results[0] != PackageManager.PERMISSION_GRANTED) {
            toast("Camera permission is required", true)
            finish()
        }
    }

    private fun createSession(): Session {
        val s = Session(this)
        // use the largest CPU image the camera offers at 30 fps: better colours and keyframes
        val filter = CameraConfigFilter(s)
            .setFacingDirection(CameraConfig.FacingDirection.BACK)
            .setTargetFps(EnumSet.of(CameraConfig.TargetFps.TARGET_FPS_30))
        s.getSupportedCameraConfigs(filter)
            .maxByOrNull { it.imageSize.width.toLong() * it.imageSize.height }
            ?.let { s.cameraConfig = it }
        val cfg = Config(s)
        cfg.focusMode = Config.FocusMode.AUTO
        cfg.updateMode = Config.UpdateMode.BLOCKING
        cfg.planeFindingMode = Config.PlaneFindingMode.HORIZONTAL
        cfg.lightEstimationMode = Config.LightEstimationMode.DISABLED
        if (s.isDepthModeSupported(Config.DepthMode.AUTOMATIC)) cfg.depthMode = Config.DepthMode.AUTOMATIC
        s.configure(cfg)
        return s
    }

    // ------------------------------------------------------------------ GL

    override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
        GLES20.glClearColor(0.08f, 0.08f, 0.1f, 1f)
        GLES20.glEnable(GLES20.GL_DEPTH_TEST)
        bg.create()
        gfx.create()
    }

    override fun onSurfaceChanged(gl: GL10?, width: Int, height: Int) {
        GLES20.glViewport(0, 0, width, height)
        vw = width
        vh = height
        surfaceChanged = true
    }

    override fun onDrawFrame(gl: GL10?) {
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT or GLES20.GL_DEPTH_BUFFER_BIT)
        val s = arSession ?: return
        if (surfaceChanged) {
            @Suppress("DEPRECATION")
            s.setDisplayGeometry(windowManager.defaultDisplay.rotation, vw, vh)
            surfaceChanged = false
        }
        s.setCameraTextureName(bg.textureId)
        val frame = try { s.update() } catch (e: Exception) { return }
        val cam = frame.camera
        bg.update(frame)
        if (showCamera) bg.draw(frame)

        val tracking = cam.trackingState == TrackingState.TRACKING
        val ft = frame.timestamp
        var tPose = 0L
        if (tracking && ft != 0L && ft != lastFrameTs) {
            tPose = mapTimestamp(ft)
            history.add(tPose, cam.displayOrientedPose)
        }
        lastFrameTs = ft
        frameCount++
        if (frameCount % 30 == 0) updateFloor(s)

        if (tracking) {
            cam.getProjectionMatrix(proj, 0, 0.03f, 100f)
            cam.getViewMatrix(view, 0)
            Matrix.multiplyMM(mvp, 0, proj, 0, view, 0)
            handleTap(frame)
        }

        var image: Image? = null
        var depth: Image? = null
        if (tracking) image = try { frame.acquireCameraImage() } catch (e: Exception) { null }
        try {
            if (image != null && engine.hasPending()) {
                depth = try { frame.acquireDepthImage16Bits() } catch (e: Exception) { null }
            }
            val sampler = if (image != null && (engine.recording || depth != null))
                ColorSampler(image, cam.pose, cam.imageIntrinsics, depth) else null
            val src = lidar
            (if (src === usbLidar) netLidar else usbLidar).queue.clear()
            engine.drain(src.queue, history, sampler)
            if (sampler != null) engine.recolor(sampler)
            if (depth != null && sampler != null) depthInfo = "${depth.width}x${depth.height}" + if (sampler.hasDepth) " ✓" else " ✗aspect"
            if (image != null && tPose != 0L) engine.maybeKeyframe(image, cam.pose, cam.imageIntrinsics, tPose)
        } finally {
            depth?.close()
            image?.close()
        }

        if (tracking) {
            val ps = settings.num("pointSize")
            gfx.syncCloud(engine)
            gfx.drawCloud(mvp, ps, engine.dispCount)
            gfx.drawLive(mvp, engine.live, engine.liveCount, ps * 1.8f)
            engine.center?.let { c ->
                val roi = settings.num("roiRadiusM")
                val fy = engine.floorY
                val ringY = if (fy != null && fy < c[1]) fy else c[1]
                ring.build(engine.cells, maxOf(1f, settings.num("cellTarget")), c, ringY, roi)
                GLES20.glEnable(GLES20.GL_BLEND)
                GLES20.glBlendFunc(GLES20.GL_SRC_ALPHA, GLES20.GL_ONE_MINUS_SRC_ALPHA)
                GLES20.glDepthMask(false)
                gfx.draw(GLES20.GL_TRIANGLES, mvp, ring.pos, ring.col, ring.count)
                gfx.draw(GLES20.GL_LINES, mvp, ring.linePos, null, ring.lineCount, 1f, floatArrayOf(0.4f, 0.85f, 1f, 1f))
                GLES20.glDepthMask(true)
                GLES20.glDisable(GLES20.GL_BLEND)
            }
        }

        val now = SystemClock.uptimeMillis()
        if (now - lastHud > 150) {
            lastHud = now
            postHud(tracking, cam.trackingFailureReason.name)
        }
    }

    /** ARCore frame timestamps -> System.nanoTime() base used for the lidar. */
    private fun mapTimestamp(ft: Long): Long {
        val mono = System.nanoTime()
        val boot = SystemClock.elapsedRealtimeNanos()
        return when {
            boot - ft in 0..500_000_000L -> { timebase = "boot"; ft - (boot - mono) }
            mono - ft in 0..500_000_000L -> { timebase = "mono"; ft }
            else -> { timebase = "est"; mono - 40_000_000L }
        }
    }

    private fun updateFloor(s: Session) {
        var best: Float? = null
        for (p in s.getAllTrackables(Plane::class.java)) {
            if (p.trackingState != TrackingState.TRACKING || p.subsumedBy != null) continue
            if (p.type != Plane.Type.HORIZONTAL_UPWARD_FACING) continue
            val y = p.centerPose.ty()
            if (best == null || y < best) best = y
        }
        engine.floorY = best
    }

    private fun handleTap(frame: Frame) {
        val t = taps.poll() ?: return
        var hit: FloatArray? = null
        for (h in frame.hitTest(t[0], t[1])) {
            val tr = h.trackable
            if ((tr is Plane && tr.isPoseInPolygon(h.hitPose)) || tr is Point || tr is DepthPoint) {
                hit = h.hitPose.translation
                break
            }
        }
        if (hit == null) hit = nearestLivePoint(t[0], t[1])
        if (hit != null) {
            engine.setCenter(hit)
            centerTapMode = false
            runOnUiThread {
                btnCenter.setTextColor(0xFFFFFFFF.toInt())
                toast("Center set – walk around the object", false)
            }
        } else {
            runOnUiThread { toast("Nothing there yet – aim the pink lidar line at the object and tap it", false) }
        }
    }

    /** Fallback for the center tap: the live lidar point closest to the tap on screen. */
    private fun nearestLivePoint(x: Float, y: Float): FloatArray? {
        val v = FloatArray(4)
        val out = FloatArray(4)
        var best: FloatArray? = null
        var bestD = 90f * 90f
        for (i in 0 until engine.liveCount) {
            v[0] = engine.live[i * 3]; v[1] = engine.live[i * 3 + 1]; v[2] = engine.live[i * 3 + 2]; v[3] = 1f
            Matrix.multiplyMV(out, 0, mvp, 0, v, 0)
            if (out[3] <= 0f) continue
            val sx = (out[0] / out[3] + 1f) / 2f * vw
            val sy = (1f - out[1] / out[3]) / 2f * vh
            val d = (sx - x) * (sx - x) + (sy - y) * (sy - y)
            if (d < bestD) { bestD = d; best = floatArrayOf(v[0], v[1], v[2]) }
        }
        return best
    }

    // ------------------------------------------------------------------ video (ARCore recording)

    private fun startVideo() {
        val s = arSession ?: return
        val dir = engine.session?.dir ?: return
        try {
            val rc = RecordingConfig(s)
                .setMp4DatasetUri(Uri.fromFile(File(dir, "arcore_session.mp4")))
                .setAutoStopOnPause(true)
            s.startRecording(rc)
            videoOn = true
        } catch (e: Exception) {
            runOnUiThread { toast("Video recording failed: ${e.message}", true) }
        }
    }

    private fun stopVideo() {
        val s = arSession ?: return
        if (!videoOn) return
        try {
            if (s.recordingStatus == RecordingStatus.OK) s.stopRecording()
        } catch (_: Exception) { }
        videoOn = false
    }

    // ------------------------------------------------------------------ HUD

    private fun postHud(tracking: Boolean, failure: String) {
        val cov = engine.coverage()
        val pct = (cov[0] * 100).toInt()
        val c = engine.center
        val latest = history.latest()
        var userPhi: Float? = null
        var userCell = -1
        if (c != null && latest != null) {
            val dx = latest.tx() - c[0]; val dy = latest.ty() - c[1]; val dz = latest.tz() - c[2]
            userPhi = Math.toDegrees(atan2(dz, dx).toDouble()).toFloat()
            userCell = engine.cellIndex(dx, dy, dz)
        }
        // hand speed over the last ~200 ms
        var fast = false
        var speedTxt = ""
        if (latest != null) {
            history.at(history.latestTime() - 200_000_000L)?.let { p0 ->
                val dx = latest.tx() - p0.tx(); val dy = latest.ty() - p0.ty(); val dz = latest.tz() - p0.tz()
                val v = sqrt(dx * dx + dy * dy + dz * dz) / 0.2f
                val dot = abs(latest.qx() * p0.qx() + latest.qy() * p0.qy() + latest.qz() * p0.qz() + latest.qw() * p0.qw()).coerceAtMost(1f)
                val w = Math.toDegrees(2.0 * acos(dot.toDouble())).toFloat() / 0.2f
                fast = v > 0.6f || w > 70f
                speedTxt = "%.2f m/s %3.0f°/s".format(v, w)
            }
        }
        val model = try { JSONObject(lidar.info).optString("model", "") } catch (_: Exception) { "" }
        val src = lidar
        val stale = System.nanoTime() - src.lastScanNs > 1_500_000_000L
        val lidarLine = when {
            src === usbLidar && !src.connected -> "LIDAR  … USB: ${src.lastError}"
            !src.connected -> "LIDAR  ✗ not connected (USB or Wi-Fi)"
            !src.synced -> "LIDAR  … syncing clocks"
            stale -> "LIDAR  ⚠ ${src.name} connected but NO lidar data"
            src === usbLidar -> "LIDAR  ✓ USB %.1f Hz  %s".format(src.scanHz, model)
            else -> "LIDAR  ✓ Wi-Fi %.1f Hz  rtt %.1f ms  %s".format(src.scanHz, src.rttMs, model)
        }
        val trackLine = if (tracking) "AR     ✓ tracking ($timebase)  $speedTxt" else "AR     ✗ $failure"
        val text = buildString {
            appendLine(lidarLine)
            appendLine(trackLine)
            appendLine("REC    " + (if (engine.recording) "● recording" else "paused") + "  kf ${engine.session?.kfCount ?: 0}  depth $depthInfo")
            appendLine("points %,d  voxels %,d  no-colour %,d".format(engine.rawCount, engine.dispCount, engine.uncolored))
            append("cover  %d%%  low %d  mid %d  high %d".format(pct, (cov[1] * 100).toInt(), (cov[2] * 100).toInt(), (cov[3] * 100).toInt()))
        }
        val hintText = when {
            src === usbLidar && !src.connected -> "USB lidar found – allow the USB permission prompt if shown"
            !src.connected -> "Lidar offline.\nPlug the lidar into the phone, or run the laptop bridge"
            stale -> "No lidar data. Is the lidar spinning / plugged in?"
            !tracking -> "Move the phone slowly so AR tracking can start ($failure)"
            centerTapMode -> "Tap the middle of the object to set its center"
            c == null -> "Tap ◎ Center, then tap the object"
            !engine.recording -> "Press ● Scan to start capturing"
            fast -> "SLOW DOWN – moving too fast"
            pct >= 95 -> "Coverage complete ✓  Press Save"
            else -> "Walk around slowly, sweep up & down.\nFill the red sectors (outer = low, inner = high)"
        }
        val cellsCopy = engine.cells.copyOf()
        val target = maxOf(1f, settings.num("cellTarget"))
        runOnUiThread {
            hud.text = text
            hint.text = hintText
            hint.setTextColor(if (fast) 0xFFFF5555.toInt() else if (pct >= 95) 0xFF66FF88.toInt() else 0xFFFFE066.toInt())
            coverageView.update(cellsCopy, target, userPhi, userCell, c != null, pct)
        }
    }

    // ------------------------------------------------------------------ settings dialog

    private fun showSettings() {
        val col = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; setPadding(48, 24, 48, 24) }
        val readers = LinkedHashMap<String, () -> Any>()
        for (f in ScanSettings.FIELDS) {
            when (f) {
                is ScanSettings.Bool -> {
                    val cb = CheckBox(this).apply { text = f.label; isChecked = settings.bool(f.key) }
                    col.addView(cb)
                    readers[f.key] = { cb.isChecked }
                }
                is ScanSettings.Num -> {
                    col.addView(TextView(this).apply { text = f.label; setPadding(0, 20, 0, 0) })
                    val et = EditText(this).apply {
                        setText(fmt(settings.num(f.key)))
                        inputType = InputType.TYPE_CLASS_NUMBER or InputType.TYPE_NUMBER_FLAG_DECIMAL or InputType.TYPE_NUMBER_FLAG_SIGNED
                        isSingleLine = true
                    }
                    col.addView(et)
                    readers[f.key] = { et.text.toString().trim().toFloatOrNull() ?: settings.num(f.key) }
                }
                is ScanSettings.Text -> {
                    col.addView(TextView(this).apply { text = f.label; setPadding(0, 20, 0, 0) })
                    val et = EditText(this).apply { setText(settings.text(f.key)); isSingleLine = true }
                    col.addView(et)
                    readers[f.key] = { et.text.toString().trim() }
                }
            }
            if (f.help.isNotEmpty()) col.addView(TextView(this).apply { text = f.help; textSize = 11f; alpha = 0.7f })
        }
        AlertDialog.Builder(this)
            .setTitle("Scanner settings")
            .setView(ScrollView(this).apply { addView(col) })
            .setPositiveButton("Save") { _, _ ->
                val oldHost = settings.host to settings.port
                settings.save(readers.mapValues { it.value() })
                if (oldHost != settings.host to settings.port) netLidar.reconnect()
            }
            .setNegativeButton("Cancel", null)
            .show()
    }

    private fun fmt(v: Float): String = if (v == v.toLong().toFloat()) v.toLong().toString() else v.toString()

    private fun toast(msg: String, long: Boolean) =
        Toast.makeText(this, msg, if (long) Toast.LENGTH_LONG else Toast.LENGTH_SHORT).show()
}
