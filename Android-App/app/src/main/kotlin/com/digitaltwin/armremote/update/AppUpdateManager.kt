package com.digitaltwin.armremote.update

import android.content.Context
import android.content.Intent
import android.net.Uri
import android.provider.Settings
import androidx.core.content.FileProvider
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.withContext
import okhttp3.OkHttpClient
import okhttp3.Request
import java.io.File
import java.io.FileOutputStream
import java.io.IOException
import java.security.MessageDigest
import java.util.concurrent.TimeUnit

sealed interface CheckReleaseResult {
    data class UpdateAvailable(val release: AppReleaseInfo) : CheckReleaseResult
    data object UpToDate : CheckReleaseResult
    data class Failure(val message: String) : CheckReleaseResult
}

class AppUpdateManager(
    private val httpClient: OkHttpClient = defaultHttpClient(),
) {
    suspend fun checkLatestRelease(
        repo: String,
        currentVersionCode: Int,
        currentVersionName: String,
    ): CheckReleaseResult = withContext(Dispatchers.IO) {
        val apiUrl = "https://api.github.com/repos/$repo/releases/latest"
        val request = Request.Builder()
            .url(apiUrl)
            .header("Accept", "application/vnd.github+json")
            .header("User-Agent", "ArmRemote-Android/$currentVersionName")
            .build()

        val bodyText = try {
            httpClient.newCall(request).execute().use { response ->
                when {
                    response.code == 404 -> return@withContext CheckReleaseResult.UpToDate
                    !response.isSuccessful -> {
                        return@withContext CheckReleaseResult.Failure(
                            "GitHub returned HTTP ${response.code}",
                        )
                    }
                    else -> response.body?.string().orEmpty()
                }
            }
        } catch (e: IOException) {
            return@withContext CheckReleaseResult.Failure(
                e.message ?: "Network error while checking for updates",
            )
        }

        val parsed = GitHubReleaseParser.parseLatestRelease(bodyText)
            ?: return@withContext CheckReleaseResult.UpToDate

        val manifest = parsed.manifestUrl?.let { fetchManifest(it, currentVersionName) }

        val resolvedVersionCode = manifest?.versionCode
        val resolvedVersionName = manifest?.versionName
            ?: parsed.tagName.removePrefix("v").removePrefix("V")
        val resolvedSha256 = manifest?.sha256Hex ?: parsed.apkDigestSha256

        val releaseInfo = AppReleaseInfo(
            versionCode = resolvedVersionCode,
            versionName = resolvedVersionName,
            tagName = parsed.tagName,
            apkUrl = parsed.apkUrl,
            apkFileName = parsed.apkFileName,
            apkSizeBytes = parsed.apkSizeBytes,
            sha256Hex = resolvedSha256,
            releaseNotes = parsed.releaseNotes,
            htmlUrl = parsed.htmlUrl,
        )

        if (UpdateVersionComparator.isNewer(
                currentVersionCode = currentVersionCode,
                currentVersionName = currentVersionName,
                remoteVersionCode = resolvedVersionCode,
                remoteVersionName = resolvedVersionName,
            )
        ) {
            CheckReleaseResult.UpdateAvailable(releaseInfo)
        } else {
            CheckReleaseResult.UpToDate
        }
    }

    private fun fetchManifest(url: String, userAgentVersion: String): UpdateManifest? {
        val request = Request.Builder()
            .url(url)
            .header("Accept", "application/json")
            .header("User-Agent", "ArmRemote-Android/$userAgentVersion")
            .build()
        return try {
            httpClient.newCall(request).execute().use { response ->
                if (!response.isSuccessful) return null
                val text = response.body?.string().orEmpty()
                GitHubReleaseParser.parseUpdateManifest(text)
            }
        } catch (_: IOException) {
            null
        }
    }

    suspend fun downloadAndVerifyApk(
        context: Context,
        release: AppReleaseInfo,
        onProgress: (Int) -> Unit,
        onVerifying: () -> Unit,
    ): File = withContext(Dispatchers.IO) {
        val updatesDir = File(context.cacheDir, UPDATES_DIR_NAME).apply { mkdirs() }
        cleanupStaleApks(context)

        val safeBaseName = release.apkFileName
            .replace(Regex("[^A-Za-z0-9._-]"), "_")
            .let { if (it.endsWith(".apk", ignoreCase = true)) it else "$it.apk" }
        val finalFile = File(updatesDir, safeBaseName)
        val tempFile = File(updatesDir, "$safeBaseName.tmp")

        val request = Request.Builder()
            .url(release.apkUrl)
            .header("User-Agent", "ArmRemote-Android")
            .build()

        val digest = MessageDigest.getInstance("SHA-256")

        try {
            httpClient.newCall(request).execute().use { response ->
                if (!response.isSuccessful) {
                    throw IOException("Download failed with HTTP ${response.code}")
                }
                val body = response.body ?: throw IOException("Empty download response")
                val expectedLength = body.contentLength().takeIf { it > 0 } ?: release.apkSizeBytes

                body.byteStream().use { input ->
                    FileOutputStream(tempFile).use { output ->
                        val buffer = ByteArray(16 * 1024)
                        var totalRead = 0L
                        var lastReported = -1
                        while (true) {
                            val read = input.read(buffer)
                            if (read == -1) break
                            output.write(buffer, 0, read)
                            digest.update(buffer, 0, read)
                            totalRead += read
                            if (expectedLength > 0L) {
                                val percent = ((totalRead * 100L) / expectedLength).toInt().coerceIn(0, 100)
                                if (percent != lastReported) {
                                    lastReported = percent
                                    onProgress(percent)
                                }
                            }
                        }
                        output.flush()
                    }
                }
            }

            onVerifying()
            val expectedSha = release.sha256Hex
            if (expectedSha != null) {
                val actualSha = digest.digest().joinToString("") { "%02x".format(it) }
                if (!actualSha.equals(expectedSha, ignoreCase = true)) {
                    tempFile.delete()
                    throw SecurityException("Downloaded APK checksum mismatch")
                }
            }

            if (finalFile.exists()) {
                finalFile.delete()
            }
            if (!tempFile.renameTo(finalFile)) {
                tempFile.copyTo(finalFile, overwrite = true)
                tempFile.delete()
            }
            finalFile
        } catch (e: Exception) {
            tempFile.delete()
            throw e
        }
    }

    companion object {
        private const val UPDATES_DIR_NAME = "updates"

        fun defaultHttpClient(): OkHttpClient = OkHttpClient.Builder()
            .connectTimeout(15, TimeUnit.SECONDS)
            .readTimeout(30, TimeUnit.SECONDS)
            .followRedirects(true)
            .followSslRedirects(true)
            .build()

        fun cleanupStaleApks(context: Context) {
            val updatesDir = File(context.cacheDir, UPDATES_DIR_NAME)
            if (!updatesDir.exists()) return
            updatesDir.listFiles()?.forEach { file ->
                if (file.isFile && (file.name.endsWith(".apk", ignoreCase = true) || file.name.endsWith(".tmp", ignoreCase = true))) {
                    file.delete()
                }
            }
        }

        /** Stateless dynamic check per Android security guidelines (never cache). */
        fun canInstallPackages(context: Context): Boolean =
            context.packageManager.canRequestPackageInstalls()

        fun createInstallIntent(context: Context, apkFile: File): Intent {
            val uri = FileProvider.getUriForFile(
                context,
                "${context.packageName}.updateprovider",
                apkFile,
            )
            return Intent(Intent.ACTION_VIEW).apply {
                setDataAndType(uri, "application/vnd.android.package-archive")
                addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION or Intent.FLAG_ACTIVITY_NEW_TASK)
            }
        }

        fun createUnknownSourcesIntent(context: Context): Intent =
            Intent(Settings.ACTION_MANAGE_UNKNOWN_APP_SOURCES, Uri.parse("package:${context.packageName}"))
    }
}
