package com.jmarsh.roommeasure

import android.Manifest
import android.app.Activity
import android.content.Intent
import android.content.pm.PackageManager
import android.graphics.Color
import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CameraManager
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.opengl.GLES20
import android.opengl.GLSurfaceView
import android.opengl.Matrix
import android.os.Bundle
import android.view.Gravity
import android.view.HapticFeedbackConstants
import android.view.View
import android.view.ViewGroup
import android.view.WindowManager
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.TextView
import android.widget.Toast
import com.google.ar.core.Anchor
import com.google.ar.core.ArCoreApk
import com.google.ar.core.Config
import com.google.ar.core.DepthPoint
import com.google.ar.core.Frame
import com.google.ar.core.Plane
import com.google.ar.core.Point
import com.google.ar.core.Pose
import com.google.ar.core.Session
import com.google.ar.core.TrackingFailureReason
import com.google.ar.core.TrackingState
import org.json.JSONArray
import java.nio.ByteOrder
import org.json.JSONObject
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.roundToLong
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Native ARCore measuring.
 *  kind = "measure": Measure (point to point, any angle) and Height (floor straight up)
 *  kind = "room":    tap floor corners, close the room, set ceiling height -> returns the room to the WebView
 */
class ArActivity : Activity(), GLSurfaceView.Renderer {

    // palette (matches the personal assistant app)
    private val PURPLE = 0xFF7D66B3.toInt()
    private val PURPLE_LINE = 0xFFB9A6E8.toInt()
    private val GOLD = 0xFFC9A24A.toInt()
    private val GOLD_LINE = 0xFFE8C46A.toInt()
    private val GREEN = 0xFF2F7D5B.toInt()
    private val GREEN_LINE = 0xFF6CC49A.toInt()
    private val DARK = 0xC81D1826.toInt()

    private lateinit var surface: GLSurfaceView
    private lateinit var overlay: Overlay
    private lateinit var tvRead: TextView
    private lateinit var tvSub: TextView
    private lateinit var tvHint: TextView
    private lateinit var tvDepth: TextView
    private lateinit var btnDone: TextView
    private lateinit var btnAdd: TextView
    private val modeButtons = mutableListOf<Pair<String, TextView>>()

    private var session: Session? = null
    private var installRequested = false
    private val bg = BackgroundRenderer()
    private var textureSet = false
    @Volatile private var geomChanged = true
    private var viewW = 1
    private var viewH = 1
    private var rotation = 0

    private var kind = "measure"
    private var metric = false
    @Volatile private var mode = "measure"   // measure | height | room
    private var depthOn = false

    // per-frame state (GL thread)
    private val camPos = FloatArray(3)
    private val camDir = FloatArray(3)
    private var hit: FloatArray? = null
    private var hitFlat = false
    private var floorY: Float? = null
    private var target: FloatArray? = null
    private var targetTop: FloatArray? = null
    private var ceilingBase: FloatArray? = null
    private var snapClose = false
    private var snappedCorner = false
    private var tracking = false
    private var frameNo = 0L
    private val viewM = FloatArray(16)
    private val projM = FloatArray(16)
    private val vpM = FloatArray(16)

    // measurements (GL thread)
    private var mFirst: Anchor? = null
    private val measures = mutableListOf<Pair<Anchor, Anchor>>()
    private var hBase: Anchor? = null
    private val heights = mutableListOf<Pair<Anchor, Float>>()
    private val corners = mutableListOf<Anchor>()
    private var roomFloorY = 0f
    private var closed = false
    private var lastHeight: Float? = null

    // wall-based room scan: two taps on each wall, corners = where neighbouring walls meet
    private val wallTaps = mutableListOf<Pair<Anchor, Anchor>>()
    private var wallPending: Anchor? = null
    private var squareUp = true
    private var frozen: List<FloatArray>? = null     // room outline once it's closed

    // panorama scan
    private val pano = PanoMapper()
    private var lastPano = 0L
    private var panoColumns: List<PanoMapper.Column> = emptyList()
    @Volatile private var panoBusy = false
    private var ceilingFromScan: Float? = null
    private val panoAnchors = ArrayList<Anchor>()
    private var lastSegPos: FloatArray? = null
    @Volatile private var furnitureOn = true     // off = only walls, doors and windows
    @Volatile private var panoStep = 1          // 1 = walk the walls, 2 = turn for the furniture
    private var miniItems: List<DrawItem> = emptyList()
    private var lastMini = 0L

    private class WLine(val px: Float, val pz: Float, val dx: Float, val dz: Float)

    private fun floorLevel(): Float = floorY ?: (camPos[1] - 1.4f)

    private fun wallLines(): List<WLine> {
        val out = ArrayList<WLine>()
        for ((a, b) in wallTaps) {
            val pa = pos(a); val pb = pos(b)
            val dx = pb[0] - pa[0]; val dz = pb[2] - pa[2]
            val l = hypot(dx, dz)
            if (l < 1e-3f) continue
            out.add(WLine((pa[0] + pb[0]) / 2f, (pa[2] + pb[2]) / 2f, dx / l, dz / l))
        }
        if (!squareUp || out.size < 2) return out
        // snap walls that are nearly square to each other onto exact 90° steps
        var sx = 0.0; var sy = 0.0
        for (l in out) { val a = atan2(l.dz.toDouble(), l.dx.toDouble()) * 4.0; sx += cos(a); sy += sin(a) }
        val base = atan2(sy, sx) / 4.0
        return out.map { l ->
            val a = atan2(l.dz.toDouble(), l.dx.toDouble())
            val k = Math.round((a - base) / (PI / 2.0))
            val snapped = base + k * (PI / 2.0)
            if (abs(a - snapped) < 12.0 * PI / 180.0) WLine(l.px, l.pz, cos(snapped).toFloat(), sin(snapped).toFloat()) else l
        }
    }

    private fun meet(a: WLine, b: WLine): FloatArray? {
        val den = a.dx * b.dz - a.dz * b.dx
        if (abs(den) < 0.34f) return null      // closer than ~20° to parallel
        val t = ((b.px - a.px) * b.dz - (b.pz - a.pz) * b.dx) / den
        return floatArrayOf(a.px + a.dx * t, floorLevel(), a.pz + a.dz * t)
    }

    /** corners between consecutive walls; cyclic adds the one between the last and first wall */
    private fun wallCorners(cyclic: Boolean): List<FloatArray?> {
        val L = wallLines()
        val out = ArrayList<FloatArray?>()
        if (cyclic) out.add(if (L.size >= 2) meet(L[L.size - 1], L[0]) else null)
        for (i in 1 until L.size) out.add(meet(L[i - 1], L[i]))
        return out
    }

    private fun outline(): List<FloatArray> = frozen ?: corners.map { pos(it) }

    private fun closeWalls() {
        val n = wallTaps.size
        if (n < 3) { toast("Mark at least 3 walls first (two taps on each)"); return }
        val cs = wallCorners(true)
        for (i in cs.indices) {
            if (cs[i] == null) {
                val a = if (i == 0) n else i
                val b = if (i == 0) 1 else i + 1
                toast("Walls $a and $b look parallel — did you skip the wall between them?")
                return
            }
        }
        frozen = cs.map { it!! }
        closed = true
        haptic()
    }

    /** In a room scan, the Measure tab snaps onto room corners so a wall can be measured end to end. */
    private fun snapToCorner() {
        snappedCorner = false
        val t = target ?: return
        val cands = ArrayList<FloatArray>()
        if (closed) cands.addAll(outline()) else { for (c in wallCorners(false)) if (c != null) cands.add(c); for (a in corners) cands.add(pos(a)) }
        var best: FloatArray? = null
        var bd = 0.25f
        for (c in cands) { val d = hdist(c, t); if (d < bd) { bd = d; best = c } }
        val b = best ?: return
        target = floatArrayOf(b[0], t[1], b[2])
        snappedCorner = true
    }

    /** Measurements taken in a room scan that run along a wall -> that wall's measured length. */
    private fun measuredWalls(pts: List<FloatArray>): JSONArray {
        val out = JSONArray()
        val n = pts.size
        for ((a, b) in measures) {
            val pa = pos(a); val pb = pos(b)
            val mx = pb[0] - pa[0]; val mz = pb[2] - pa[2]
            val ml = hypot(mx, mz)
            if (ml < 0.5f) continue
            var bestI = -1
            var bestD = 0.6f
            for (i in 0 until n) {
                val p = pts[i]; val q = pts[(i + 1) % n]
                val wx = q[0] - p[0]; val wz = q[2] - p[2]
                val wl = hypot(wx, wz)
                if (wl < 0.3f) continue
                val cosA = abs((mx * wx + mz * wz) / (ml * wl))
                if (cosA < 0.966f) continue      // more than 15° off the wall's direction
                // distance of both ends from the wall line
                val da = abs((pa[0] - p[0]) * wz - (pa[2] - p[2]) * wx) / wl
                val db = abs((pb[0] - p[0]) * wz - (pb[2] - p[2]) * wx) / wl
                val d = max(da, db)
                if (d < bestD) { bestD = d; bestI = i }
            }
            if (bestI >= 0) {
                val o = JSONObject()
                o.put("wall", bestI)
                o.put("length", Math.round(ml * 1000.0) / 1000.0)
                out.put(o)
            }
        }
        return out
    }

    private fun ceilingTarget() {
        val c = nearestCorner() ?: return
        val v = rayVertical(c) ?: return
        target = v
        ceilingBase = c
        targetTop = floatArrayOf(c[0], max(v[1], c[1]), c[2])
    }

    // furniture recognition (room scan only)
    private var detector: SceneDetector? = null
    private var sensorRot = 90
    private var lastCapture = 0L

    private var lastRead = ""
    private var lastSub = ""
    private var lastHint = ""
    private var lastDone = ""

    // ------------------------------------------------------------------ UI

    private fun dp(v: Float): Int = (v * resources.displayMetrics.density).toInt()

    private fun pill(label: String, bgColor: Int, size: Float = 15f, fg: Int = Color.WHITE): TextView {
        val t = TextView(this)
        t.text = label
        t.setTextColor(fg)
        t.textSize = size
        t.typeface = Typeface.DEFAULT_BOLD
        t.gravity = Gravity.CENTER
        val g = GradientDrawable()
        g.setColor(bgColor)
        g.cornerRadius = dp(40f).toFloat()
        t.background = g
        t.setPadding(dp(16f), dp(9f), dp(16f), dp(9f))
        return t
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        kind = intent.getStringExtra("kind") ?: "measure"
        metric = (intent.getStringExtra("units") ?: "imperial") == "metric"
        mode = if (kind == "room") "pano" else "measure"
        if (kind == "room") detector = SceneDetector()

        val root = FrameLayout(this)
        surface = GLSurfaceView(this)
        surface.setPreserveEGLContextOnPause(true)
        surface.setEGLContextClientVersion(2)
        surface.setEGLConfigChooser(8, 8, 8, 8, 16, 0)
        surface.setRenderer(this)
        surface.renderMode = GLSurfaceView.RENDERMODE_CONTINUOUSLY
        root.addView(surface, FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT))

        overlay = Overlay(this)
        root.addView(overlay, FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT))

        // top: modes, readout, sub, hint
        val top = LinearLayout(this)
        top.orientation = LinearLayout.VERTICAL
        top.gravity = Gravity.CENTER_HORIZONTAL
        top.setPadding(dp(12f), dp(38f), dp(12f), 0)

        val modesRow = LinearLayout(this)
        modesRow.orientation = LinearLayout.HORIZONTAL
        modesRow.gravity = Gravity.CENTER
        val modesBg = GradientDrawable()
        modesBg.setColor(DARK)
        modesBg.cornerRadius = dp(40f).toFloat()
        modesRow.background = modesBg
        modesRow.setPadding(dp(4f), dp(4f), dp(4f), dp(4f))
        run {
            val tabs = if (kind == "room") listOf("pano" to "Panorama", "walls" to "Walls", "room" to "Corners", "measure" to "Measure") else listOf("measure" to "Measure", "height" to "Height")
            for ((key, label) in tabs) {
                val b = pill(label, Color.TRANSPARENT, 14f)
                b.setOnClickListener { setMode(key) }
                modeButtons.add(key to b)
                modesRow.addView(b)
            }
        }
        top.addView(modesRow, LinearLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT))

        tvRead = pill("—", DARK, 32f)
        tvRead.minWidth = dp(150f)
        val lpRead = LinearLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT)
        lpRead.topMargin = dp(10f)
        top.addView(tvRead, lpRead)

        tvSub = pill("", 0x99000000.toInt(), 15f)
        tvSub.visibility = View.GONE
        val lpSub = LinearLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT)
        lpSub.topMargin = dp(6f)
        top.addView(tvSub, lpSub)

        tvHint = pill("Starting camera…", 0x8C000000.toInt(), 14f)
        tvHint.typeface = Typeface.DEFAULT
        val lpHint = LinearLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT)
        lpHint.topMargin = dp(8f)
        top.addView(tvHint, lpHint)

        root.addView(top, FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT, Gravity.TOP))

        // back + depth badge
        val back = pill("‹", DARK, 22f)
        back.setPadding(dp(14f), dp(2f), dp(14f), dp(6f))
        back.setOnClickListener { finish() }
        val lpBack = FrameLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT, Gravity.TOP or Gravity.START)
        lpBack.setMargins(dp(12f), dp(40f), 0, 0)
        root.addView(back, lpBack)

        tvDepth = pill("", DARK, 11f)
        tvDepth.setPadding(dp(10f), dp(5f), dp(10f), dp(5f))
        tvDepth.visibility = View.GONE
        val lpDepth = FrameLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT, Gravity.BOTTOM or Gravity.END)
        lpDepth.setMargins(0, 0, dp(14f), dp(130f))
        root.addView(tvDepth, lpDepth)

        if (kind == "room") {
            val furn = pill("Furniture: On", GOLD, 12f)
            furn.setPadding(dp(12f), dp(7f), dp(12f), dp(7f))
            furn.setOnClickListener {
                furnitureOn = !furnitureOn
                furn.text = if (furnitureOn) "Furniture: On" else "Furniture: Off"
                val g = GradientDrawable(); g.setColor(if (furnitureOn) GOLD else DARK); g.cornerRadius = dp(40f).toFloat()
                furn.background = g
                Toast.makeText(this, if (furnitureOn) "Furniture will be placed" else "Only walls, doors and windows", Toast.LENGTH_SHORT).show()
            }
            val lpF = FrameLayout.LayoutParams(ViewGroup.LayoutParams.WRAP_CONTENT, ViewGroup.LayoutParams.WRAP_CONTENT, Gravity.BOTTOM or Gravity.END)
            lpF.setMargins(0, 0, dp(14f), dp(165f))
            root.addView(furn, lpF)
        }

        // bottom: undo, add, done
        val bottom = LinearLayout(this)
        bottom.orientation = LinearLayout.HORIZONTAL
        bottom.gravity = Gravity.CENTER_VERTICAL
        bottom.setPadding(dp(18f), 0, dp(18f), dp(34f))
        val undo = pill("Undo", DARK, 15f)
        undo.minWidth = dp(96f)
        undo.setOnClickListener { surface.queueEvent { undo() } }
        btnAdd = pill("+", if (kind == "room") GREEN else PURPLE, 40f)
        btnAdd.typeface = Typeface.DEFAULT
        val addBg = GradientDrawable()
        addBg.shape = GradientDrawable.OVAL
        addBg.setColor(if (kind == "room") GREEN else PURPLE)
        addBg.setStroke(dp(5f), 0x88FFFFFF.toInt())
        btnAdd.background = addBg
        btnAdd.setPadding(0, 0, 0, dp(4f))
        btnAdd.setOnClickListener { surface.queueEvent { addPoint() } }
        btnDone = pill("Clear", DARK, 15f)
        btnDone.minWidth = dp(96f)
        btnDone.setOnClickListener { surface.queueEvent { done() } }
        val spacer1 = View(this)
        val spacer2 = View(this)
        bottom.addView(undo)
        bottom.addView(spacer1, LinearLayout.LayoutParams(0, 1, 1f))
        bottom.addView(btnAdd, LinearLayout.LayoutParams(dp(84f), dp(84f)))
        bottom.addView(spacer2, LinearLayout.LayoutParams(0, 1, 1f))
        bottom.addView(btnDone)
        root.addView(bottom, FrameLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT, Gravity.BOTTOM))

        setContentView(root)
        setMode(mode)
    }

    private fun setMode(m: String) {
        mode = m
        for ((key, b) in modeButtons) {
            val g = GradientDrawable()
            g.setColor(if (key == m) (if (kind == "room") GREEN else PURPLE) else Color.TRANSPARENT)
            g.cornerRadius = dp(40f).toFloat()
            b.background = g
        }
    }

    private fun haptic() {
        runOnUiThread { overlay.performHapticFeedback(HapticFeedbackConstants.VIRTUAL_KEY) }
    }

    private fun toast(msg: String) {
        runOnUiThread { Toast.makeText(this, msg, Toast.LENGTH_SHORT).show() }
    }

    // ------------------------------------------------------------------ lifecycle

    override fun onResume() {
        super.onResume()
        @Suppress("DEPRECATION")
        rotation = windowManager.defaultDisplay.rotation
        if (session == null) {
            try {
                val status = ArCoreApk.getInstance().requestInstall(this, !installRequested)
                if (status == ArCoreApk.InstallStatus.INSTALL_REQUESTED) {
                    installRequested = true
                    return
                }
                if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
                    requestPermissions(arrayOf(Manifest.permission.CAMERA), 1)
                    return
                }
                val s = Session(this)
                val cfg = Config(s)
                cfg.setPlaneFindingMode(Config.PlaneFindingMode.HORIZONTAL_AND_VERTICAL)
                cfg.setUpdateMode(Config.UpdateMode.LATEST_CAMERA_IMAGE)
                cfg.setFocusMode(Config.FocusMode.AUTO)
                if (s.isDepthModeSupported(Config.DepthMode.AUTOMATIC)) {
                    cfg.setDepthMode(Config.DepthMode.AUTOMATIC)
                    depthOn = true
                }
                s.configure(cfg)
                session = s
                try {
                    val cm = getSystemService(CAMERA_SERVICE) as CameraManager
                    sensorRot = cm.getCameraCharacteristics(s.cameraConfig.cameraId).get(CameraCharacteristics.SENSOR_ORIENTATION) ?: 90
                } catch (e: Exception) { sensorRot = 90 }
                runOnUiThread {
                    if (!depthOn && mode == "pano") { setMode("walls"); Toast.makeText(this, "Panorama needs depth sensing — using Walls", Toast.LENGTH_LONG).show() }
                    tvDepth.text = if (depthOn) "Depth sensing on" else "No depth sensing"
                    tvDepth.visibility = View.VISIBLE
                }
            } catch (e: Exception) {
                Toast.makeText(this, "AR isn't available: ${e.javaClass.simpleName} ${e.message ?: ""}", Toast.LENGTH_LONG).show()
                finish()
                return
            }
        }
        try {
            session?.resume()
        } catch (e: Exception) {
            Toast.makeText(this, "Camera is busy: ${e.message ?: ""}", Toast.LENGTH_LONG).show()
            session = null
            finish()
            return
        }
        surface.onResume()
        geomChanged = true
    }

    override fun onPause() {
        super.onPause()
        surface.onPause()
        session?.pause()
    }

    override fun onDestroy() {
        panoExec.shutdown()
        detector?.close()
        detector = null
        session?.close()
        session = null
        super.onDestroy()
    }

    override fun onRequestPermissionsResult(requestCode: Int, permissions: Array<out String>, grantResults: IntArray) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults)
        if (grantResults.isEmpty() || grantResults[0] != PackageManager.PERMISSION_GRANTED) {
            Toast.makeText(this, "Room Measure needs the camera to measure", Toast.LENGTH_LONG).show()
            finish()
        }
    }

    // ------------------------------------------------------------------ GL

    override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
        GLES20.glClearColor(0f, 0f, 0f, 1f)
        bg.create()
        textureSet = false
    }

    override fun onSurfaceChanged(gl: GL10?, width: Int, height: Int) {
        GLES20.glViewport(0, 0, width, height)
        viewW = width
        viewH = height
        geomChanged = true
    }

    override fun onDrawFrame(gl: GL10?) {
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT or GLES20.GL_DEPTH_BUFFER_BIT)
        val s = session ?: return
        if (!textureSet) {
            s.setCameraTextureName(bg.textureId)
            textureSet = true
        }
        if (geomChanged) {
            s.setDisplayGeometry(rotation, viewW, viewH)
            geomChanged = false
        }
        val frame: Frame = try { s.update() } catch (e: Exception) { return }
        bg.draw(frame)

        val cam = frame.camera
        tracking = cam.trackingState == TrackingState.TRACKING
        if (!tracking) {
            overlay.items = emptyList()
            overlay.locked = false
            overlay.postInvalidate()
            val hint = when (cam.trackingFailureReason) {
                TrackingFailureReason.INSUFFICIENT_LIGHT -> "Too dark — turn on more light"
                TrackingFailureReason.EXCESSIVE_MOTION -> "Moving too fast — slow down"
                TrackingFailureReason.INSUFFICIENT_FEATURES -> "Point at something with more detail or texture"
                TrackingFailureReason.CAMERA_UNAVAILABLE -> "Camera unavailable"
                else -> "Move your phone slowly side to side to start"
            }
            updateTexts("—", "", hint)
            return
        }

        cam.getViewMatrix(viewM, 0)
        cam.getProjectionMatrix(projM, 0, 0.05f, 300f)
        Matrix.multiplyMM(vpM, 0, projM, 0, viewM, 0)
        val pose = cam.displayOrientedPose
        camPos[0] = pose.tx(); camPos[1] = pose.ty(); camPos[2] = pose.tz()
        val z = pose.zAxis
        val n = sqrt(z[0] * z[0] + z[1] * z[1] + z[2] * z[2])
        camDir[0] = -z[0] / n; camDir[1] = -z[1] / n; camDir[2] = -z[2] / n

        frameNo++
        if (frameNo % 15L == 0L) updateFloor(s)
        hitTest(frame)
        computeTarget()
        maybeCapture(frame)
        if (mode == "pano" && !closed && !panoBusy) panoCollect(frame)
        buildOverlay()
    }

    /** Panorama: note which way we're looking, where we stand, and (5x a second) add a depth image. */
    private fun panoCollect(frame: Frame) {
        pano.markView(camDir[0], camDir[1], camDir[2])
        // a new anchor about every metre walked; points are stored relative to it
        val ls = lastSegPos
        if (ls == null || hypot(camPos[0] - ls[0], camPos[2] - ls[2]) > 1.0f) {
            val an = anchorAt(camPos)
            if (an != null) { panoAnchors.add(an); pano.newSeg(); lastSegPos = camPos.copyOf() }
        }
        val anc = panoAnchors.lastOrNull() ?: return
        val am = FloatArray(16)
        anc.pose.toMatrix(am, 0)
        val inv = FloatArray(16)
        if (!Matrix.invertM(inv, 0, am, 0)) return
        pano.addSpot(camPos[0], camPos[1], camPos[2], inv)
        val now = System.currentTimeMillis()
        if (!depthOn || now - lastPano < 200L) return
        lastPano = now
        val cam = frame.camera
        try {
            val di = frame.acquireDepthImage16Bits()
            try {
                val pl = di.planes[0]
                val sb = pl.buffer.order(ByteOrder.LITTLE_ENDIAN).asShortBuffer()
                val arr = ShortArray(sb.remaining())
                sb.get(arr)
                val dw = di.width
                val dh = di.height
                // use whichever camera intrinsics match the depth image's shape
                val ti = cam.textureIntrinsics
                val ii = cam.imageIntrinsics
                val ta = ti.imageDimensions[0].toFloat() / max(1, ti.imageDimensions[1])
                val ia = ii.imageDimensions[0].toFloat() / max(1, ii.imageDimensions[1])
                val da = dw.toFloat() / max(1, dh)
                val intr = if (abs(ta - da) < abs(ia - da)) ti else ii
                val sx = dw.toFloat() / max(1, intr.imageDimensions[0])
                val sy = dh.toFloat() / max(1, intr.imageDimensions[1])
                val f = intr.focalLength
                val pp = intr.principalPoint
                val m = FloatArray(16)
                cam.pose.toMatrix(m, 0)
                pano.addDepth(arr, dw, dh, pl.rowStride / 2, f[0] * sx, f[1] * sy, pp[0] * sx, pp[1] * sy, m, inv, camPos[1])
            } finally {
                di.close()
            }
        } catch (e: Exception) { }
    }

    private val panoExec = java.util.concurrent.Executors.newSingleThreadExecutor()

    private fun panoFinish() {
        if (pano.frames < 15) { toast("Turn slowly around the room first, until the rings fill in"); return }
        if (panoBusy) return
        panoBusy = true
        val fl = floorLevel()
        val mats = panoAnchors.map { val mm = FloatArray(16); it.pose.toMatrix(mm, 0); mm }
        runOnUiThread { tvHint.text = "Building the floor plan…" }
        panoExec.execute {
            val res = try { pano.compute(fl, mats) } catch (e: Exception) { null }
            surface.queueEvent {
                panoBusy = false
                if (res == null) {
                    toast("Couldn't find the walls yet — turn again with the phone tilted up so the tops of the walls show")
                } else {
                    frozen = res.outline
                    panoColumns = res.columns
                    closed = true
                    val cy = res.ceilingY
                    ceilingFromScan = if (cy != null) cy - fl else null
                    val ch = ceilingFromScan
                    finishRoom(if (ch != null && ch > 1.8f && ch < 6f) ch else 2.44f)
                }
            }
        }
    }

    /** About once a second during a room scan, hand a camera snapshot (+ depth) to the recogniser. */
    private fun maybeCapture(frame: Frame) {
        val det = detector ?: return
        val now = System.currentTimeMillis()
        if (det.busy || now - lastCapture < 900L) return
        lastCapture = now
        val cam = frame.camera
        val image = try { frame.acquireCameraImage() } catch (e: Exception) { return }
        val w = image.width
        val h = image.height
        val nv21 = try { SceneDetector.yuvToNv21(image) } catch (e: Exception) { null } finally { image.close() }
        if (nv21 == null) return

        var depth: ShortArray? = null
        var dw = 0
        var dh = 0
        var drow = 0
        if (depthOn) {
            try {
                val di = frame.acquireDepthImage16Bits()
                try {
                    val pl = di.planes[0]
                    val sb = pl.buffer.order(ByteOrder.LITTLE_ENDIAN).asShortBuffer()
                    val arr = ShortArray(sb.remaining())
                    sb.get(arr)
                    depth = arr
                    dw = di.width
                    dh = di.height
                    drow = pl.rowStride / 2
                } finally {
                    di.close()
                }
            } catch (e: Exception) { depth = null }
        }

        val intr = cam.imageIntrinsics
        val f = intr.focalLength
        val pp = intr.principalPoint
        val dims = intr.imageDimensions
        val sx = if (dims[0] > 0) w.toFloat() / dims[0] else 1f
        val sy = if (dims[1] > 0) h.toFloat() / dims[1] else 1f
        val m = FloatArray(16)
        cam.pose.toMatrix(m, 0)
        det.submit(Capture(
            nv21, w, h, sensorRot,
            f[0] * sx, f[1] * sy, pp[0] * sx, pp[1] * sy,
            m, camPos[0], camPos[1], camPos[2],
            depth, dw, dh, drow, floorY
        ))
    }

    // ------------------------------------------------------------------ geometry

    private fun updateFloor(s: Session) {
        var minY: Float? = null
        for (pl in s.getAllTrackables(Plane::class.java)) {
            if (pl.trackingState != TrackingState.TRACKING) continue
            if (pl.type != Plane.Type.HORIZONTAL_UPWARD_FACING) continue
            if (pl.subsumedBy != null) continue
            val y = pl.centerPose.ty()
            if (y > camPos[1] - 0.3f) continue   // tables at chest height are not the floor
            if (minY == null || y < minY) minY = y
        }
        val f = floorY
        if (minY != null && (f == null || minY < f - 0.08f)) floorY = minY
    }

    private fun hitTest(frame: Frame) {
        hit = null
        hitFlat = false
        val results = try { frame.hitTest(viewW / 2f, viewH / 2f) } catch (e: Exception) { return }
        for (r in results) {
            val t = r.trackable
            val ok = when (t) {
                is Plane -> t.trackingState == TrackingState.TRACKING && t.isPoseInPolygon(r.hitPose)
                is DepthPoint -> t.trackingState == TrackingState.TRACKING
                is Point -> t.trackingState == TrackingState.TRACKING
                else -> false
            }
            if (!ok) continue
            val p = r.hitPose
            hit = floatArrayOf(p.tx(), p.ty(), p.tz())
            val ny = p.yAxis[1]
            hitFlat = (t is Plane && t.type == Plane.Type.HORIZONTAL_UPWARD_FACING) || (t is DepthPoint && ny > 0.85f)
            if (hitFlat && p.ty() < camPos[1] - 0.3f) {
                val y = p.ty()
                val f = floorY
                if (f == null || y < f - 0.08f) floorY = y
                else if (abs(y - f) < 0.08f) floorY = f * 0.9f + y * 0.1f
            }
            break
        }
    }

    private fun rayFloor(y: Float): FloatArray? {
        if (camDir[1] > -0.02f) return null
        val t = (y - camPos[1]) / camDir[1]
        if (t <= 0f || t > 150f) return null
        return floatArrayOf(camPos[0] + camDir[0] * t, camPos[1] + camDir[1] * t, camPos[2] + camDir[2] * t)
    }

    /** Where the aim ray meets the upright plane through [base] that faces the camera. */
    private fun rayVertical(base: FloatArray): FloatArray? {
        var nx = camPos[0] - base[0]
        var nz = camPos[2] - base[2]
        val l = hypot(nx, nz)
        if (l < 0.01f) return null
        nx /= l; nz /= l
        val den = nx * camDir[0] + nz * camDir[2]
        if (abs(den) < 1e-4f) return null
        val t = (nx * (base[0] - camPos[0]) + nz * (base[2] - camPos[2])) / den
        if (t <= 0f || t > 300f) return null
        return floatArrayOf(camPos[0] + camDir[0] * t, camPos[1] + camDir[1] * t, camPos[2] + camDir[2] * t)
    }

    private fun farFloor(): FloatArray? {
        val f = floorY ?: return null
        return rayFloor(f)
    }

    private fun pos(a: Anchor): FloatArray {
        val p = a.pose
        return floatArrayOf(p.tx(), p.ty(), p.tz())
    }

    private fun dist(a: FloatArray, b: FloatArray): Float {
        val dx = a[0] - b[0]; val dy = a[1] - b[1]; val dz = a[2] - b[2]
        return sqrt(dx * dx + dy * dy + dz * dz)
    }

    private fun hdist(a: FloatArray, b: FloatArray): Float = hypot(a[0] - b[0], a[2] - b[2])

    private fun nearestCorner(): FloatArray? {
        var best: FloatArray? = null
        var bestA = Float.MAX_VALUE
        val fl = hypot(camDir[0], camDir[2])
        val pts = outline()
        if (pts.isEmpty()) return null
        if (fl < 1e-4f) return pts[0]
        val fx = camDir[0] / fl
        val fz = camDir[2] / fl
        for (p in pts) {
            var vx = p[0] - camPos[0]
            var vz = p[2] - camPos[2]
            val vl = hypot(vx, vz)
            if (vl < 0.01f) continue
            vx /= vl; vz /= vl
            val ang = acos(max(-1f, min(1f, vx * fx + vz * fz)))
            if (ang < bestA) { bestA = ang; best = p }
        }
        return best
    }

    private fun computeTarget() {
        target = null
        targetTop = null
        snapClose = false
        ceilingBase = null
        val up = camDir[1] > -0.12f
        if ((mode == "walls" || mode == "room") && closed) { ceilingTarget(); return }
        when (mode) {
            "walls" -> target = hit
            "pano" -> target = null
            "measure" -> {
                val first = mFirst
                if (first == null) {
                    target = hit ?: farFloor()
                } else {
                    val a = pos(first)
                    val v = rayVertical(a)
                    val h = hit
                    var hitOk = h != null
                    val f = floorY
                    if (h != null && up && hitFlat && f != null && abs(h[1] - f) < 0.1f) hitOk = false
                    if (h != null && hitOk && up && v != null && hdist(h, v) > 0.5f) hitOk = false
                    target = if (hitOk) h else if (up && v != null) v else (farFloor() ?: v)
                }
                if (kind == "room") snapToCorner()
            }
            "height" -> {
                val b = hBase
                if (b == null) {
                    val g = farFloor()
                    val h = hit
                    target = if (h != null && hitFlat) h else (g ?: h)
                    val f = floorY
                    val t = target
                    if (t != null && f != null) t[1] = f
                } else {
                    val base = pos(b)
                    val v = rayVertical(base)
                    if (v != null) {
                        target = v
                        targetTop = floatArrayOf(base[0], max(v[1], base[1]), base[2])
                    }
                }
            }
            else -> { // room (corners)
                if (corners.isNotEmpty()) {
                    var p = rayFloor(roomFloorY)
                    if (p != null && corners.size >= 3 && dist(p, pos(corners[0])) < 0.15f) {
                        p = pos(corners[0])
                        snapClose = true
                    }
                    target = p
                } else {
                    val h = hit
                    target = if (h != null && hitFlat) h else farFloor()
                }
            }
        }
    }

    // ------------------------------------------------------------------ actions (GL thread)

    private fun anchorAt(p: FloatArray): Anchor? {
        val s = session ?: return null
        return try { s.createAnchor(Pose.makeTranslation(p[0], p[1], p[2])) } catch (e: Exception) { null }
    }

    private fun addPoint() {
        if (!tracking) { toast("Move the phone slowly until tracking starts"); return }
        val t = target
        if (mode == "pano") { toast("No tapping needed — just turn slowly. Tap Done when the rings are full."); return }
        if (t == null) {
            if (mode == "walls" && !closed) { toast("Point at the wall until the circle turns green"); return }
            toast(if (mode == "height" || corners.isEmpty()) "Aim at the floor first — move the phone slowly to find it" else "No surface found — move the phone slowly")
            return
        }
        if ((mode == "walls" || mode == "room") && closed) {
            val top = targetTop ?: return
            val c = ceilingBase ?: return
            finishRoom(top[1] - c[1])
            return
        }
        when (mode) {
            "walls" -> {
                val pend = wallPending
                if (pend == null) {
                    wallPending = anchorAt(t)
                } else {
                    if (hdist(pos(pend), t) < 0.4f) { toast("Move further along the same wall (at least 2 ft)"); return }
                    val b = anchorAt(t) ?: return
                    wallTaps.add(pend to b)
                    wallPending = null
                    haptic()
                }
            }
            "measure" -> {
                val first = mFirst
                if (first == null) {
                    mFirst = anchorAt(t)
                } else {
                    val b = anchorAt(t) ?: return
                    measures.add(first to b)
                    mFirst = null
                    haptic()
                }
            }
            "height" -> {
                val base = hBase
                if (base == null) {
                    hBase = anchorAt(t)
                } else {
                    val top = targetTop ?: return
                    val h = max(0f, top[1] - pos(base)[1])
                    if (h < 0.02f) { toast("Tilt up to the top first"); return }
                    heights.add(base to h)
                    lastHeight = h
                    hBase = null
                    haptic()
                }
            }
            else -> {
                if (snapClose) { closeRoom(); return }
                if (corners.isEmpty()) roomFloorY = t[1]
                val a = anchorAt(floatArrayOf(t[0], roomFloorY, t[2])) ?: return
                corners.add(a)
                haptic()
            }
        }
    }

    private fun closeRoom() {
        if (corners.size < 3) { toast("Tap at least 3 corners first"); return }
        frozen = corners.map { val p = pos(it); floatArrayOf(p[0], roomFloorY, p[2]) }
        closed = true
        haptic()
    }

    private fun undo() {
        when (mode) {
            "measure" -> {
                val f = mFirst
                if (f != null) { f.detach(); mFirst = null }
                else if (measures.isNotEmpty()) { val m = measures.removeAt(measures.size - 1); m.first.detach(); m.second.detach() }
            }
            "height" -> {
                val b = hBase
                if (b != null) { b.detach(); hBase = null }
                else if (heights.isNotEmpty()) { heights.removeAt(heights.size - 1).first.detach() }
            }
            "pano" -> {
                pano.reset(); for (a in panoAnchors) a.detach(); panoAnchors.clear(); lastSegPos = null
                panoStep = 1; toast("Panorama restarted")
            }
            "walls" -> {
                val pend = wallPending
                if (closed) { closed = false; frozen = null }
                else if (pend != null) { pend.detach(); wallPending = null }
                else if (wallTaps.isNotEmpty()) { val w = wallTaps.removeAt(wallTaps.size - 1); w.first.detach(); w.second.detach() }
            }
            else -> {
                if (closed) { closed = false; frozen = null }
                else if (corners.isNotEmpty()) corners.removeAt(corners.size - 1).detach()
            }
        }
    }

    private fun done() {
        when (mode) {
            "measure" -> {
                mFirst?.detach(); mFirst = null
                for (m in measures) { m.first.detach(); m.second.detach() }
                measures.clear()
            }
            "height" -> {
                hBase?.detach(); hBase = null
                for (h in heights) h.first.detach()
                heights.clear()
            }
            else -> {
                if (closed) {
                    val lh = lastHeight
                    finishRoom(if (lh != null && lh > 1.8f && lh < 6f) lh else 2.44f)
                } else if (mode == "pano") {
                    if (panoStep == 1 && !furnitureOn) panoFinish()
                    else if (panoStep == 1) {
                        if (pano.frames < 15) toast("Scan the walls first")
                        else { panoStep = 2; toast("Step 2: stand near the middle and turn slowly for the furniture") }
                    } else panoFinish()
                } else if (mode == "walls") closeWalls() else closeRoom()
            }
        }
    }

    private fun finishRoom(h: Float) {
        if (h < 1.5f || h > 10f) { toast("That height looks off — aim at the ceiling again, or tap Skip"); return }
        val pts = outline()
        if (pts.size < 3) return
        val o = pts[0]
        val a = atan2(pts[1][2] - o[2], pts[1][0] - o[0])
        val c = cos(-a)
        val s = sin(-a)
        val arr = JSONArray()
        for (p in pts) {
            val x = p[0] - o[0]
            val z = p[2] - o[2]
            val xr = x * c - z * s
            val zr = x * s + z * c
            val pair = JSONArray()
            pair.put(Math.round(xr * 10000.0) / 10000.0)
            pair.put(Math.round(zr * 10000.0) / 10000.0)
            arr.put(pair)
        }
        val objs = JSONArray()
        val det = detector
        if (det != null) {
            for (fo in det.confirmed()) {
                if (!furnitureOn && fo.type != "door" && fo.type != "window") continue
                val x = fo.x - o[0]
                val z = fo.z - o[2]
                val xr = x * c - z * s
                val zr = x * s + z * c
                val theta = atan2(fo.facingX, fo.facingZ) + a
                val ob = JSONObject()
                ob.put("type", fo.type)
                ob.put("label", fo.label)
                ob.put("x", Math.round(xr * 1000.0) / 1000.0)
                ob.put("z", Math.round(zr * 1000.0) / 1000.0)
                ob.put("rot", Math.round(Math.toDegrees(theta.toDouble())))
                ob.put("w", Math.round(fo.w * 100.0) / 100.0)
                ob.put("h", Math.round(fo.tall * 100.0) / 100.0)
                objs.put(ob)
            }
        }
        val json = JSONObject()
        for (col in panoColumns) {
            val x = col.x - o[0]
            val z = col.z - o[2]
            val ob = JSONObject()
            ob.put("type", "column")
            ob.put("label", "Column")
            ob.put("x", Math.round((x * c - z * s) * 1000.0) / 1000.0)
            ob.put("z", Math.round((x * s + z * c) * 1000.0) / 1000.0)
            ob.put("rot", Math.round(-Math.toDegrees((col.angle - a).toDouble())))
            ob.put("w", Math.round(col.w * 100.0) / 100.0)
            ob.put("d", Math.round(col.d * 100.0) / 100.0)
            ob.put("h", Math.round(h * 100.0) / 100.0)
            objs.put(ob)
        }
        json.put("objects", objs)
        json.put("measured", measuredWalls(pts))
        json.put("points", arr)
        json.put("height", Math.round(h * 1000.0) / 1000.0)
        runOnUiThread {
            setResult(RESULT_OK, Intent().putExtra("room", json.toString()))
            finish()
        }
    }

    // ------------------------------------------------------------------ drawing

    private fun clip(p: FloatArray): FloatArray {
        val v = floatArrayOf(p[0], p[1], p[2], 1f)
        val out = FloatArray(4)
        Matrix.multiplyMV(out, 0, vpM, 0, v, 0)
        return out
    }

    private fun toScreen(c: FloatArray): FloatArray =
        floatArrayOf((c[0] / c[3] + 1f) / 2f * viewW, (1f - c[1] / c[3]) / 2f * viewH)

    private val NEAR = 0.06f

    private fun project(p: FloatArray): FloatArray? {
        val c = clip(p)
        if (c[3] < NEAR) return null
        return toScreen(c)
    }

    private fun lineItem(out: MutableList<DrawItem>, a: FloatArray, b: FloatArray, color: Int, dashed: Boolean = false) {
        var ca = clip(a)
        var cb = clip(b)
        if (ca[3] < NEAR && cb[3] < NEAR) return
        if (ca[3] < NEAR || cb[3] < NEAR) {
            val t = (NEAR - ca[3]) / (cb[3] - ca[3])
            val m = FloatArray(4) { i -> ca[i] + (cb[i] - ca[i]) * t }
            if (ca[3] < NEAR) ca = m else cb = m
        }
        val sa = toScreen(ca)
        val sb = toScreen(cb)
        out.add(DrawItem(DrawItem.LINE, sa[0], sa[1], sb[0], sb[1], color, null, dashed))
    }

    private fun dotItem(out: MutableList<DrawItem>, p: FloatArray, color: Int) {
        val s = project(p) ?: return
        out.add(DrawItem(DrawItem.DOT, s[0], s[1], color = color))
    }

    private fun labelItem(out: MutableList<DrawItem>, a: FloatArray, b: FloatArray, text: String, color: Int) {
        val m = floatArrayOf((a[0] + b[0]) / 2f, (a[1] + b[1]) / 2f + 0.03f, (a[2] + b[2]) / 2f)
        val s = project(m) ?: return
        out.add(DrawItem(DrawItem.LABEL, s[0], s[1], color = color, text = text))
    }

    private fun parts(a: FloatArray, b: FloatArray): String {
        val v = abs(b[1] - a[1])
        val h = hdist(a, b)
        return if (v > 0.05f && h > 0.05f) "↔ ${fmt(h)}    ↕ ${fmt(v)}" else ""
    }

    private fun buildOverlay() {
        val out = ArrayList<DrawItem>()
        var read = "—"
        var sub = ""
        var hint: String
        val t = target

        when (if (mode == "walls" && closed) "room" else mode) {
            "pano" -> {
                val cx = viewW / 2f
                val cy = viewH / 2f
                val dpx = resources.displayMetrics.density
                val curYaw = atan2(camDir[0].toDouble(), (-camDir[2]).toDouble())
                if (panoStep == 1) out.addAll(miniMap())
                for (band in (if (panoStep == 1) IntRange.EMPTY else 0..0)) {
                    val rr = (if (band == 0) 74f else 90f) * dpx
                    val on = if (band == 0) GREEN_LINE else GOLD_LINE
                    for (b in 0 until PanoMapper.BINS) {
                        val centre = (b + 0.5) / PanoMapper.BINS * 2 * PI - PI
                        var delta = Math.toDegrees(centre - curYaw)
                        while (delta > 180) delta -= 360
                        while (delta < -180) delta += 360
                        val start = (-90 + delta - 7).toFloat()
                        out.add(DrawItem(DrawItem.ARC, cx, cy, start, 14f, if (pano.cover[band][b]) on else 0x55FFFFFF, r = rr))
                    }
                }
                val lowDone = pano.cover[0].count { it }
                if (panoStep == 1) {
                    read = "Step 1 · walls"
                    hint = if (panoBusy) "Building the floor plan…"
                    else (if (pano.frames < 40) "Small room: stand in the middle and turn slowly. Large or odd-shaped: walk around 4–6 ft from the walls. Keep the camera tilted up a little so the tops of the walls show." 
                          else "Keep going until every wall shows on the map, then tap " + (if (furnitureOn) "Next" else "Done"))
                } else {
                    read = "Step 2 · furniture ${(lowDone * 100 / PanoMapper.BINS)}%"
                    hint = if (panoBusy) "Building the floor plan…"
                    else if (lowDone < PanoMapper.BINS * 0.85) "Stand near the middle. Turn slowly all the way around, phone level, pausing on each piece of furniture."
                    else "Tap Done to build the floor plan"
                }
                sub = drawFound(out)
            }
            "walls" -> {
                // tapped spots and the wall line through each pair
                for ((a, b) in wallTaps) { val pa = pos(a); val pb = pos(b); dotItem(out, pa, GREEN); dotItem(out, pb, GREEN); lineItem(out, pa, pb, 0x996CC49A.toInt(), true) }
                // walls drawn on the floor, corner to corner, with lengths
                val cs = wallCorners(false)
                val fl = floorLevel()
                val lines = wallLines()
                for (i in lines.indices) {
                    val l = lines[i]
                    val start = if (i >= 1) cs.getOrNull(i - 1) else null
                    val end = cs.getOrNull(i)
                    val a = start ?: floatArrayOf(l.px - l.dx * 0.6f, fl, l.pz - l.dz * 0.6f)
                    val b = end ?: floatArrayOf(l.px + l.dx * 0.6f, fl, l.pz + l.dz * 0.6f)
                    lineItem(out, a, b, GREEN_LINE)
                    if (start != null && end != null) labelItem(out, a, b, fmt(dist(a, b)), GREEN)
                }
                for (c in cs) if (c != null) dotItem(out, c, GOLD)
                val pend = wallPending
                if (pend != null) {
                    val pa = pos(pend)
                    dotItem(out, pa, GREEN)
                    if (t != null) lineItem(out, pa, t, Color.WHITE, true)
                    hint = "Now tap another spot further along the SAME wall"
                    read = "Wall ${wallTaps.size + 1}"
                } else {
                    hint = if (wallTaps.isEmpty()) "Tap any clear spot on a wall (any height), then a second spot further along it. Sweep slowly so I can spot the furniture."
                    else if (wallTaps.size < 3) "Next wall, going around the room in order: tap two spots on it"
                    else "Next wall, or tap Close room when every wall is done"
                    read = if (wallTaps.isEmpty()) "Walls" else "${wallTaps.size} wall${if (wallTaps.size > 1) "s" else ""}"
                }
                if (t == null) hint = "Point at a wall until the circle turns green"
                sub = drawFound(out)
            }
            "measure" -> {
                if (kind == "room") {
                    val ol = if (closed) outline() else emptyList()
                    for (i in ol.indices) lineItem(out, ol[i], ol[(i + 1) % ol.size], 0x996CC49A.toInt())
                    if (!closed) for (c in wallCorners(false)) if (c != null) dotItem(out, c, GOLD)
                    if (!closed) for (c in corners) dotItem(out, pos(c), GOLD)
                    if (closed) for (c in ol) dotItem(out, c, GOLD)
                }
                for ((a, b) in measures) {
                    val pa = pos(a); val pb = pos(b)
                    lineItem(out, pa, pb, PURPLE_LINE)
                    dotItem(out, pa, PURPLE); dotItem(out, pb, PURPLE)
                    labelItem(out, pa, pb, fmt(dist(pa, pb)), PURPLE)
                }
                val first = mFirst
                if (first != null) {
                    val pa = pos(first)
                    dotItem(out, pa, PURPLE)
                    if (t != null) {
                        lineItem(out, pa, t, Color.WHITE, true)
                        val d = dist(pa, t)
                        labelItem(out, pa, t, fmt(d), PURPLE)
                        read = fmt(d)
                        sub = parts(pa, t)
                    }
                    hint = if (kind == "room") "Aim at the other end of the wall — it snaps to the corner (gold ring)" else "Aim at the end point and tap +. Any angle works — floor, wall, door top."
                } else {
                    if (measures.isNotEmpty()) {
                        val (a, b) = measures[measures.size - 1]
                        read = fmt(dist(pos(a), pos(b)))
                        sub = parts(pos(a), pos(b))
                    }
                    hint = if (kind == "room") "Measure a wall corner to corner — it snaps to the gold corners, and the plan uses this real length" else "Aim at the start point and tap +"
                }
            }
            "height" -> {
                for ((a, h) in heights) {
                    val pa = pos(a)
                    val pb = floatArrayOf(pa[0], pa[1] + h, pa[2])
                    lineItem(out, pa, pb, GOLD_LINE)
                    dotItem(out, pa, GOLD); dotItem(out, pb, GOLD)
                    labelItem(out, pa, pb, fmt(h), GOLD)
                }
                val base = hBase
                val top = targetTop
                if (base != null) {
                    val pa = pos(base)
                    dotItem(out, pa, GOLD)
                    if (top != null) {
                        lineItem(out, pa, top, Color.WHITE, true)
                        val h = top[1] - pa[1]
                        labelItem(out, pa, top, fmt(h), GOLD)
                        read = fmt(h)
                        sub = "base is ${fmt(hdist(pa, camPos))} away"
                    }
                    hint = "Tilt up to the very top (door top, ceiling, roof) and tap +"
                } else {
                    if (heights.isNotEmpty()) read = fmt(heights[heights.size - 1].second)
                    hint = "Aim at the floor right at the base (bottom of the door or wall) and tap +"
                }
            }
            else -> {
                val pts = if (closed) outline() else corners.map { pos(it) }
                for (i in 1 until pts.size) {
                    lineItem(out, pts[i - 1], pts[i], GREEN_LINE)
                    labelItem(out, pts[i - 1], pts[i], fmt(dist(pts[i - 1], pts[i])), GREEN)
                }
                if (closed && pts.size >= 3) {
                    lineItem(out, pts[pts.size - 1], pts[0], GREEN_LINE)
                    labelItem(out, pts[pts.size - 1], pts[0], fmt(dist(pts[pts.size - 1], pts[0])), GREEN)
                }
                for (p in pts) dotItem(out, p, GREEN)
                sub = drawFound(out)
                if (closed) {
                    val c = ceilingBase
                    val top = targetTop
                    if (c != null && top != null) {
                        lineItem(out, c, top, Color.WHITE, true)
                        val h = top[1] - c[1]
                        labelItem(out, c, top, fmt(h), GOLD)
                        read = "Ceiling " + fmt(h)
                    }
                    hint = "Aim at the ceiling straight above any corner and tap +  (or Skip)"
                } else if (pts.isNotEmpty() && t != null) {
                    val last = pts[pts.size - 1]
                    lineItem(out, last, t, Color.WHITE, true)
                    labelItem(out, last, t, fmt(dist(last, t)), GREEN)
                    read = if (snapClose) "Close room ✓" else fmt(dist(last, t))
                    if (pts.size >= 2 && !snapClose) lineItem(out, t, pts[0], 0x996CC49A.toInt(), true)
                    hint = if (pts.size < 3) "Next corner — go around the room in order, then tap +"
                    else "Next corner, or tap Close room when you've done them all"
                } else {
                    hint = if (pts.isEmpty()) "Aim at a floor corner and tap +. Sweep slowly across the room so I can spot the furniture." else "Aim at the floor"
                    if (pts.isNotEmpty()) read = "${pts.size} corners"
                }
            }
        }

        if (t != null && !(mode == "height" && hBase != null) && !((mode == "room" || mode == "walls") && closed)) {
            val s = project(t)
            if (s != null) out.add(DrawItem(DrawItem.RING, s[0], s[1], color = if (mode == "measure" && snappedCorner) GOLD_LINE else if (hit != null) GREEN_LINE else Color.WHITE))
        }
        if (t == null && mode != "room" && mode != "walls" && mode != "pano") hint = if (floorY == null) "Point at the floor and move slowly until it's found" else hint

        overlay.items = out
        overlay.locked = hit != null
        overlay.postInvalidate()
        updateTexts(read, sub, hint)
    }

    /** Top-down sketch of the walls seen so far (upper wall points), centred on you, north up. */
    private fun miniMap(): List<DrawItem> {
        val now = System.currentTimeMillis()
        if (now - lastMini < 400L) return miniItems
        lastMini = now
        val d = resources.displayMetrics.density
        val size = 150f * d
        val x0 = 14f * d
        val y0 = viewH - 150f * d - size
        val span = 14f                       // metres across the map
        val sc = size / span
        val items = ArrayList<DrawItem>()
        items.add(DrawItem(DrawItem.BOX, x0, y0, x0 + size, y0 + size, 0x99101018.toInt()))
        val cx = camPos[0]; val cz = camPos[2]
        val cell = max(2f * d, 0.1f * sc)
        var n = 0
        for ((k, w) in pano.mini) {
            if (w < 0.25f) continue
            val mx = pano.miniX(k) - cx; val mz = pano.miniZ(k) - cz
            if (abs(mx) > span / 2 || abs(mz) > span / 2) continue
            val sx = x0 + size / 2 + mx * sc; val sy = y0 + size / 2 + mz * sc
            items.add(DrawItem(DrawItem.BOX, sx, sy, sx + cell, sy + cell, GREEN_LINE))
            if (++n > 3000) break
        }
        for (sp in pano.spots) {
            val mx = sp[0] - cx; val mz = sp[1] - cz
            if (abs(mx) > span / 2 || abs(mz) > span / 2) continue
            val sx = x0 + size / 2 + mx * sc; val sy = y0 + size / 2 + mz * sc
            items.add(DrawItem(DrawItem.BOX, sx - d, sy - d, sx + d, sy + d, 0xAAFFFFFF.toInt()))
        }
        val ccx = x0 + size / 2; val ccy = y0 + size / 2
        items.add(DrawItem(DrawItem.LINE, ccx, ccy, ccx + camDir[0] * 18f * d, ccy + camDir[2] * 18f * d, GOLD_LINE))
        items.add(DrawItem(DrawItem.DOT, ccx, ccy, color = GOLD))
        miniItems = items
        return items
    }

    /** Small see-through tags for recognised things; returns the "Found: …" line. */
    private fun drawFound(out: MutableList<DrawItem>): String {
        val det = detector ?: return ""
        val names = LinkedHashSet<String>()
        val lift = 34f * resources.displayMetrics.density
        for (fo in det.snapshot()) {
            if (!furnitureOn && fo.type != "door" && fo.type != "window") continue
            val ok = fo.count >= 2 || fo.conf >= 0.9f
            val sp = project(floatArrayOf(fo.x, fo.y, fo.z)) ?: continue
            if (ok) {
                out.add(DrawItem(DrawItem.RING, sp[0], sp[1], color = GOLD_LINE))
                out.add(DrawItem(DrawItem.TAG, sp[0], sp[1] - lift, color = GOLD_LINE, text = fo.label))
                names.add(fo.label)
            } else {
                out.add(DrawItem(DrawItem.RING, sp[0], sp[1], color = 0x88FFFFFF.toInt()))
            }
        }
        if (names.isEmpty()) return ""
        return "Found: " + names.take(5).joinToString(", ") + if (names.size > 5) " +${names.size - 5}" else ""
    }

    private fun updateTexts(read: String, sub: String, hint: String) {
        val doneLabel = when (mode) {
            "pano" -> if (panoStep == 1 && furnitureOn) "Next" else "Done"
            "room", "walls" -> if (closed) "Skip" else "Close room"
            else -> "Clear"
        }
        if (read == lastRead && sub == lastSub && hint == lastHint && doneLabel == lastDone) return
        lastRead = read; lastSub = sub; lastHint = hint; lastDone = doneLabel
        runOnUiThread {
            tvRead.text = read
            tvSub.text = sub
            tvSub.visibility = if (sub.isEmpty()) View.GONE else View.VISIBLE
            tvHint.text = hint
            btnDone.text = doneLabel
        }
    }

    // ------------------------------------------------------------------ units

    private fun fmt(m: Float): String {
        if (metric) {
            return if (m < 1f) String.format("%.1f cm", m * 100f) else String.format("%.2f m", m)
        }
        val q = (m / 0.0254 * 4.0).roundToLong() / 4.0
        val ft = floor(q / 12.0 + 1e-9).toInt()
        val inch = q - ft * 12
        val whole = floor(inch + 1e-9).toInt()
        val frac = ((inch - whole) * 4.0).roundToLong()
        val fr = when (frac) { 1L -> "¼"; 2L -> "½"; 3L -> "¾"; else -> "" }
        val s = (if (whole != 0 || fr.isEmpty()) whole.toString() else "") + fr + "\""
        return if (ft > 0) "$ft' $s" else s
    }
}
