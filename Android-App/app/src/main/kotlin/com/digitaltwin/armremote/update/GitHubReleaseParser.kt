package com.digitaltwin.armremote.update

import org.json.JSONObject

data class ParsedGitHubRelease(
    val tagName: String,
    val releaseNotes: String,
    val htmlUrl: String,
    val apkUrl: String,
    val apkFileName: String,
    val apkSizeBytes: Long,
    val apkDigestSha256: String?,
    val manifestUrl: String?,
)

data class UpdateManifest(
    val versionCode: Int?,
    val versionName: String?,
    val apkFileName: String?,
    val sha256Hex: String?,
)

object GitHubReleaseParser {
    private val sha256Regex = Regex("^[0-9a-f]{64}$")

    fun parseLatestRelease(jsonText: String): ParsedGitHubRelease? {
        val root = try {
            JSONObject(jsonText)
        } catch (_: Exception) {
            return null
        }

        val tagName = root.optString("tag_name", "").trim()
        if (tagName.isEmpty()) return null

        val releaseNotes = if (root.isNull("body")) "" else root.optString("body", "").trim()
        val htmlUrl = root.optString("html_url", "").trim()
        val assets = root.optJSONArray("assets") ?: return null

        var apkUrl: String? = null
        var apkFileName: String? = null
        var apkSizeBytes = 0L
        var apkDigestSha256: String? = null
        var manifestUrl: String? = null

        for (i in 0 until assets.length()) {
            val asset = assets.optJSONObject(i) ?: continue
            val name = asset.optString("name", "").trim()
            val url = asset.optString("browser_download_url", "").trim()
            if (name.isEmpty() || url.isEmpty()) continue

            if (apkUrl == null && name.endsWith(".apk", ignoreCase = true)) {
                apkUrl = url
                apkFileName = name
                apkSizeBytes = asset.optLong("size", 0L).coerceAtLeast(0L)
                val digest = if (asset.isNull("digest")) null else asset.optString("digest", "")
                apkDigestSha256 = normalizeSha256(digest)
            } else if (manifestUrl == null && name.equals("update-manifest.json", ignoreCase = true)) {
                manifestUrl = url
            }
        }

        if (apkUrl == null || apkFileName == null) return null

        return ParsedGitHubRelease(
            tagName = tagName,
            releaseNotes = releaseNotes,
            htmlUrl = htmlUrl,
            apkUrl = apkUrl,
            apkFileName = apkFileName,
            apkSizeBytes = apkSizeBytes,
            apkDigestSha256 = apkDigestSha256,
            manifestUrl = manifestUrl,
        )
    }

    fun parseUpdateManifest(jsonText: String): UpdateManifest? {
        val root = try {
            JSONObject(jsonText)
        } catch (_: Exception) {
            return null
        }
        val versionCode = if (root.has("versionCode") && !root.isNull("versionCode")) {
            root.optInt("versionCode", -1).takeIf { it > 0 }
        } else {
            null
        }
        val versionName = if (root.has("versionName") && !root.isNull("versionName")) {
            root.optString("versionName", "").trim().ifEmpty { null }
        } else {
            null
        }
        val apkFileName = if (root.has("apkFileName") && !root.isNull("apkFileName")) {
            root.optString("apkFileName", "").trim().ifEmpty { null }
        } else {
            null
        }
        val rawSha = if (root.has("sha256") && !root.isNull("sha256")) {
            root.optString("sha256", "")
        } else {
            null
        }
        return UpdateManifest(
            versionCode = versionCode,
            versionName = versionName,
            apkFileName = apkFileName,
            sha256Hex = normalizeSha256(rawSha),
        )
    }

    fun normalizeSha256(raw: String?): String? {
        if (raw.isNullOrBlank()) return null
        val cleaned = raw.trim()
            .removePrefix("sha256:")
            .removePrefix("SHA256:")
            .trim()
            .lowercase()
        return if (sha256Regex.matches(cleaned)) cleaned else null
    }
}
