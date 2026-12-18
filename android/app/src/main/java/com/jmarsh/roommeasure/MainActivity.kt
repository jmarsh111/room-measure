package com.jmarsh.roommeasure

import android.Manifest
import android.annotation.SuppressLint
import android.app.Activity
import android.content.ContentValues
import android.content.Intent
import android.content.pm.PackageManager
import android.os.Build
import android.os.Bundle
import android.provider.MediaStore
import android.util.Base64
import android.webkit.GeolocationPermissions
import android.webkit.JavascriptInterface
import android.webkit.PermissionRequest
import android.webkit.WebChromeClient
import android.webkit.WebResourceRequest
import android.webkit.WebResourceResponse
import android.webkit.WebView
import android.webkit.WebViewClient
import android.widget.Toast
import androidx.webkit.WebViewAssetLoader

/**
 * Hosts the Room Measure screens (home, floor plan, 3D designer, tilt and GPS tools) in a WebView,
 * and hands camera measuring and room scanning to the native ARCore screen (ArActivity).
 */
class MainActivity : Activity() {

    private lateinit var web: WebView
    private var pendingWebPermission: PermissionRequest? = null
    private var pendingGeoOrigin: String? = null
    private var pendingGeoCallback: GeolocationPermissions.Callback? = null

    companion object {
        const val REQ_AR = 10
        const val REQ_CAM = 11
        const val REQ_LOC = 12
        const val START_URL = "https://appassets.androidplatform.net/assets/web/index.html"
    }

    @SuppressLint("SetJavaScriptEnabled")
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        web = WebView(this)
        setContentView(web)

        val loader = WebViewAssetLoader.Builder()
            .addPathHandler("/assets/", WebViewAssetLoader.AssetsPathHandler(this))
            .build()

        val s = web.settings
        s.javaScriptEnabled = true
        s.domStorageEnabled = true
        s.databaseEnabled = true
        s.mediaPlaybackRequiresUserGesture = false
        s.setGeolocationEnabled(true)

        web.webViewClient = object : WebViewClient() {
            override fun shouldInterceptRequest(view: WebView, request: WebResourceRequest): WebResourceResponse? {
                return loader.shouldInterceptRequest(request.url)
            }
        }

        web.webChromeClient = object : WebChromeClient() {
            override fun onPermissionRequest(request: PermissionRequest) {
                runOnUiThread {
                    if (checkSelfPermission(Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED) {
                        request.grant(request.resources)
                    } else {
                        pendingWebPermission = request
                        requestPermissions(arrayOf(Manifest.permission.CAMERA), REQ_CAM)
                    }
                }
            }

            override fun onGeolocationPermissionsShowPrompt(origin: String, callback: GeolocationPermissions.Callback) {
                if (checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) == PackageManager.PERMISSION_GRANTED) {
                    callback.invoke(origin, true, false)
                } else {
                    pendingGeoOrigin = origin
                    pendingGeoCallback = callback
                    requestPermissions(
                        arrayOf(Manifest.permission.ACCESS_FINE_LOCATION, Manifest.permission.ACCESS_COARSE_LOCATION),
                        REQ_LOC
                    )
                }
            }
        }

        web.addJavascriptInterface(Bridge(), "RoomMeasureNative")

        if (savedInstanceState != null) web.restoreState(savedInstanceState) else web.loadUrl(START_URL)
    }

    override fun onSaveInstanceState(outState: Bundle) {
        super.onSaveInstanceState(outState)
        web.saveState(outState)
    }

    override fun onRequestPermissionsResult(requestCode: Int, permissions: Array<out String>, grantResults: IntArray) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults)
        val ok = grantResults.isNotEmpty() && grantResults[0] == PackageManager.PERMISSION_GRANTED
        if (requestCode == REQ_CAM) {
            val r = pendingWebPermission
            if (r != null) { if (ok) r.grant(r.resources) else r.deny() }
            pendingWebPermission = null
        } else if (requestCode == REQ_LOC) {
            val o = pendingGeoOrigin
            val c = pendingGeoCallback
            if (o != null && c != null) c.invoke(o, ok, false)
            pendingGeoOrigin = null
            pendingGeoCallback = null
        }
    }

    @Deprecated("Deprecated in Java")
    override fun onActivityResult(requestCode: Int, resultCode: Int, data: Intent?) {
        super.onActivityResult(requestCode, resultCode, data)
        if (requestCode == REQ_AR && resultCode == RESULT_OK && data != null) {
            val json = data.getStringExtra("room") ?: return
            web.evaluateJavascript("window.onNativeRoom && window.onNativeRoom($json)", null)
        }
    }

    @Deprecated("Deprecated in Java")
    override fun onBackPressed() {
        web.evaluateJavascript("(window.nativeBack && window.nativeBack()) ? 'yes' : 'no'") { result ->
            if (result == null || !result.contains("yes")) finish()
        }
    }

    inner class Bridge {
        @JavascriptInterface
        fun startAR(kind: String, units: String) {
            runOnUiThread {
                val i = Intent(this@MainActivity, ArActivity::class.java)
                    .putExtra("kind", kind)
                    .putExtra("units", units)
                @Suppress("DEPRECATION")
                startActivityForResult(i, REQ_AR)
            }
        }

        @JavascriptInterface
        fun shareImage(dataUrl: String, name: String) {
            runOnUiThread {
                try {
                    val bytes = Base64.decode(dataUrl.substringAfter(","), Base64.DEFAULT)
                    val values = ContentValues()
                    values.put(MediaStore.Images.Media.DISPLAY_NAME, name)
                    values.put(MediaStore.Images.Media.MIME_TYPE, "image/png")
                    if (Build.VERSION.SDK_INT >= 29) values.put(MediaStore.Images.Media.RELATIVE_PATH, "Pictures/Room Measure")
                    val uri = contentResolver.insert(MediaStore.Images.Media.EXTERNAL_CONTENT_URI, values)
                    if (uri == null) {
                        Toast.makeText(this@MainActivity, "Couldn't save the image", Toast.LENGTH_LONG).show()
                    } else {
                        contentResolver.openOutputStream(uri)?.use { it.write(bytes) }
                        val send = Intent(Intent.ACTION_SEND)
                            .setType("image/png")
                            .putExtra(Intent.EXTRA_STREAM, uri)
                            .addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION)
                        startActivity(Intent.createChooser(send, "Share floor plan"))
                    }
                } catch (e: Exception) {
                    Toast.makeText(this@MainActivity, "Couldn't save: ${e.message}", Toast.LENGTH_LONG).show()
                }
            }
        }

        @JavascriptInterface
        fun version(): String {
            return try {
                packageManager.getPackageInfo(packageName, 0).versionName ?: ""
            } catch (e: Exception) {
                ""
            }
        }
    }
}
