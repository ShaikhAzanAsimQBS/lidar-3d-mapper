package com.lidarscan.app

import android.app.PendingIntent
import android.content.Context
import android.content.Intent
import android.hardware.usb.UsbManager
import com.hoho.android.usbserial.driver.UsbSerialPort
import com.hoho.android.usbserial.driver.UsbSerialProber
import org.json.JSONObject
import java.io.IOException
import java.util.concurrent.ConcurrentLinkedQueue

/** Where lidar revolutions come from: the laptop bridge (network) or a lidar plugged into the phone. */
interface LidarSource {
    val queue: ConcurrentLinkedQueue<LidarScan>
    val name: String
    val connected: Boolean
    val synced: Boolean
    val info: String
    val scanHz: Float
    val rttMs: Float
    val lastScanNs: Long
    val lastError: String
    fun start()
    fun stop()
}

/**
 * RPLIDAR (A1/A2 standard scan) plugged straight into the phone's USB-C port (OTG).
 * Same protocol as bridge/lidar_bridge.py; timestamps come from the phone clock, so no sync is needed.
 */
class UsbLidar(private val ctx: Context) : LidarSource {

    companion object {
        const val ACTION_USB_PERMISSION = "com.lidarscan.app.USB_PERMISSION"
        private val MODELS = mapOf(0x18 to "RPLIDAR A1M8", 0x28 to "RPLIDAR A2", 0x41 to "RPLIDAR C1", 0x61 to "RPLIDAR S2")
    }

    override val queue = ConcurrentLinkedQueue<LidarScan>()
    override val name = "USB"
    @Volatile override var connected = false; private set
    override val synced get() = connected
    @Volatile override var info = ""; private set
    @Volatile override var scanHz = 0f; private set
    override val rttMs = 0f
    @Volatile override var lastScanNs = 0L; private set
    @Volatile override var lastError = ""; private set
    /** true while a supported USB-serial device is attached (even before permission / first scan) */
    @Volatile var attached = false; private set

    @Volatile private var running = false
    private var thread: Thread? = null
    @Volatile private var port: UsbSerialPort? = null
    private var permissionAsked = false

    private val usb = ctx.getSystemService(Context.USB_SERVICE) as UsbManager

    override fun start() {
        if (running) return
        running = true
        thread = Thread({ loop() }, "usb-lidar").apply { isDaemon = true; start() }
    }

    override fun stop() {
        running = false
        thread?.interrupt()
        thread = null
    }

    private fun loop() {
        while (running) {
            try {
                val driver = UsbSerialProber.getDefaultProber().findAllDrivers(usb).firstOrNull()
                attached = driver != null
                if (driver == null) {
                    permissionAsked = false
                    lastError = "no USB lidar"
                    sleep(1000); continue
                }
                if (!usb.hasPermission(driver.device)) {
                    lastError = "waiting for USB permission"
                    if (!permissionAsked) {
                        permissionAsked = true
                        val pi = PendingIntent.getBroadcast(
                            ctx, 0, Intent(ACTION_USB_PERMISSION).setPackage(ctx.packageName),
                            PendingIntent.FLAG_MUTABLE
                        )
                        usb.requestPermission(driver.device, pi)
                    }
                    sleep(500); continue
                }
                val conn = usb.openDevice(driver.device)
                if (conn == null) { lastError = "openDevice failed"; sleep(1000); continue }
                val p = driver.ports[0]
                p.open(conn)
                port = p
                try {
                    p.setParameters(115200, 8, UsbSerialPort.STOPBITS_1, UsbSerialPort.PARITY_NONE)
                    runLidar(p)
                } finally {
                    try { p.write(byteArrayOf(0xA5.toByte(), 0x25), 100) } catch (_: Exception) { }
                    try { p.setDTR(true) } catch (_: Exception) { }      // motor off
                    try { p.close() } catch (_: Exception) { }
                    port = null
                }
            } catch (e: Exception) {
                lastError = e.javaClass.simpleName + ": " + (e.message ?: "")
            }
            connected = false
            scanHz = 0f
            if (running) sleep(1000)
        }
    }

    private fun sleep(ms: Long) = try { Thread.sleep(ms) } catch (_: InterruptedException) { }

    // ------------------------------------------------------------------ RPLIDAR protocol

    private val rx = ByteArray(4096)
    private var pend = ByteArray(16384)
    private var pendLen = 0

    private fun fill(p: UsbSerialPort, timeoutMs: Int): Int {
        val n = p.read(rx, timeoutMs)
        if (n > 0) {
            if (pendLen + n > pend.size) pend = pend.copyOf(maxOf(pend.size * 2, pendLen + n))
            System.arraycopy(rx, 0, pend, pendLen, n)
            pendLen += n
        }
        return n
    }

    private fun consume(n: Int) {
        System.arraycopy(pend, n, pend, 0, pendLen - n)
        pendLen -= n
    }

    private fun readExact(p: UsbSerialPort, n: Int, timeoutMs: Long): ByteArray {
        val end = System.currentTimeMillis() + timeoutMs
        while (pendLen < n) {
            if (System.currentTimeMillis() > end) throw IOException("lidar timeout")
            fill(p, 100)
        }
        val out = pend.copyOf(n)
        consume(n)
        return out
    }

    private fun drain(p: UsbSerialPort) {
        val end = System.currentTimeMillis() + 150
        while (System.currentTimeMillis() < end) if (fill(p, 30) <= 0) break
        pendLen = 0
    }

    private fun cmd(p: UsbSerialPort, c: Int) = p.write(byteArrayOf(0xA5.toByte(), c.toByte()), 200)

    private fun descriptor(p: UsbSerialPort) {
        val d = readExact(p, 7, 1500)
        if (d[0] != 0xA5.toByte() || d[1] != 0x5A.toByte()) throw IOException("bad lidar descriptor")
    }

    private fun runLidar(p: UsbSerialPort) {
        // stop anything left running, then identify the device
        cmd(p, 0x25); sleep(100); drain(p)
        p.setDTR(false)                       // DTR low = motor on (A1/A2 USB adapter)
        cmd(p, 0x50); descriptor(p)
        val inf = readExact(p, 20, 1500)
        cmd(p, 0x52); descriptor(p)
        val health = readExact(p, 3, 1500)[0].toInt() and 0xff
        val model = MODELS[inf[0].toInt() and 0xff] ?: "RPLIDAR 0x%02x".format(inf[0].toInt() and 0xff)
        info = JSONObject().put("model", model)
            .put("firmware", "${inf[2].toInt() and 0xff}.%02d".format(inf[1].toInt() and 0xff))
            .put("hardware", inf[3].toInt() and 0xff).put("health", health).put("port", "USB").toString()
        sleep(1000)                           // let the motor reach speed
        drain(p)
        cmd(p, 0x20); descriptor(p)
        connected = true
        lastError = ""

        var ang = FloatArray(512); var dist = FloatArray(512); var q = ByteArray(512); var m = 0
        var revPrev = 0L
        var hzCount = 0; var hzT0 = System.nanoTime()
        while (running) {
            val n = fill(p, 200)
            val tArrive = System.nanoTime()
            if (n <= 0) {
                if (System.nanoTime() - maxOf(lastScanNs, hzT0) > 2_000_000_000L) throw IOException("lidar stopped sending")
                continue
            }
            var i = 0
            while (i + 5 <= pendLen) {
                val b0 = pend[i].toInt() and 0xff
                val b1 = pend[i + 1].toInt() and 0xff
                val start = b0 and 1
                if (start == ((b0 shr 1) and 1) || (b1 and 1) == 0) { i++; continue }   // resync
                if (start == 1 && m > 0) {
                    val tEnd = tArrive
                    var tStart = if (revPrev != 0L) revPrev else tEnd - 180_000_000L
                    if (tEnd - tStart > 1_000_000_000L) tStart = tEnd - 180_000_000L
                    queue.add(LidarScan(tStart, tEnd, m, ang.copyOf(m), dist.copyOf(m), q.copyOf(m)))
                    while (queue.size > 64) queue.poll()
                    revPrev = tEnd
                    lastScanNs = tEnd
                    m = 0
                    hzCount++
                    if (tEnd - hzT0 > 1_000_000_000L) { scanHz = hzCount * 1e9f / (tEnd - hzT0); hzCount = 0; hzT0 = tEnd }
                }
                if (m == ang.size) { ang = ang.copyOf(m * 2); dist = dist.copyOf(m * 2); q = q.copyOf(m * 2) }
                ang[m] = ((b1 shr 1) or ((pend[i + 2].toInt() and 0xff) shl 7)) / 64f
                dist[m] = ((pend[i + 3].toInt() and 0xff) or ((pend[i + 4].toInt() and 0xff) shl 8)) / 4000f
                q[m] = (b0 shr 2).toByte()
                m++
                i += 5
            }
            consume(i)
        }
    }
}
