package com.digitaltwin.armremote.update

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test

class AppUpdaterTest {
    @Test
    fun versionComparatorPrefersVersionCode() {
        assertTrue(
            UpdateVersionComparator.isNewer(
                currentVersionCode = 2,
                currentVersionName = "1.1.0",
                remoteVersionCode = 3,
                remoteVersionName = "1.1.0",
            ),
        )
        assertFalse(
            UpdateVersionComparator.isNewer(
                currentVersionCode = 3,
                currentVersionName = "1.1.0",
                remoteVersionCode = 2,
                remoteVersionName = "2.0.0",
            ),
        )
        assertFalse(
            UpdateVersionComparator.isNewer(
                currentVersionCode = 2,
                currentVersionName = "1.1.0",
                remoteVersionCode = 2,
                remoteVersionName = "1.1.0",
            ),
        )
    }

    @Test
    fun versionComparatorFallsBackToSemver() {
        assertTrue(
            UpdateVersionComparator.isNewer(
                currentVersionCode = 2,
                currentVersionName = "1.1.0",
                remoteVersionCode = null,
                remoteVersionName = "v1.1.1",
            ),
        )
        assertTrue(
            UpdateVersionComparator.isNewer(
                currentVersionCode = 2,
                currentVersionName = "1.1.0",
                remoteVersionCode = null,
                remoteVersionName = "V1.2.0-beta1",
            ),
        )
        assertFalse(
            UpdateVersionComparator.isNewer(
                currentVersionCode = 2,
                currentVersionName = "1.1.0",
                remoteVersionCode = null,
                remoteVersionName = "v1.1.0",
            ),
        )
        assertFalse(
            UpdateVersionComparator.isNewer(
                currentVersionCode = 2,
                currentVersionName = "1.2.0",
                remoteVersionCode = null,
                remoteVersionName = "v1.1.9",
            ),
        )
    }

    @Test
    fun parseLatestReleaseExtractsApkManifestAndDigest() {
        val validDigest = "a".repeat(64)
        val json = """
            {
              "tag_name": "v1.2.0",
              "body": "Added smoother IK jog",
              "html_url": "https://github.com/KhandakerSiamAhmed/Digital-Twin-Arm-Remote/releases/tag/v1.2.0",
              "assets": [
                {
                  "name": "arm-remote-v1.2.0.apk",
                  "browser_download_url": "https://example.com/arm-remote-v1.2.0.apk",
                  "size": 12345678,
                  "digest": "sha256:$validDigest"
                },
                {
                  "name": "update-manifest.json",
                  "browser_download_url": "https://example.com/update-manifest.json",
                  "size": 256
                }
              ]
            }
        """.trimIndent()

        val parsed = GitHubReleaseParser.parseLatestRelease(json)
        assertNotNull(parsed)
        assertEquals("v1.2.0", parsed!!.tagName)
        assertEquals("Added smoother IK jog", parsed.releaseNotes)
        assertEquals("arm-remote-v1.2.0.apk", parsed.apkFileName)
        assertEquals(12345678L, parsed.apkSizeBytes)
        assertEquals(validDigest, parsed.apkDigestSha256)
        assertEquals("https://example.com/update-manifest.json", parsed.manifestUrl)
    }

    @Test
    fun parseLatestReleaseReturnsNullWithoutApkAsset() {
        val json = """
            {
              "tag_name": "v1.2.0",
              "assets": [
                {
                  "name": "update-manifest.json",
                  "browser_download_url": "https://example.com/update-manifest.json"
                }
              ]
            }
        """.trimIndent()
        assertNull(GitHubReleaseParser.parseLatestRelease(json))
    }

    @Test
    fun parseUpdateManifestAndNormalizeSha256() {
        val upperHex = "0123456789ABCDEF".repeat(4)
        val manifestJson = """
            {
              "versionCode": 5,
              "versionName": "1.2.3",
              "apkFileName": "arm-remote-v1.2.3.apk",
              "sha256": "SHA256:$upperHex"
            }
        """.trimIndent()
        val manifest = GitHubReleaseParser.parseUpdateManifest(manifestJson)
        assertNotNull(manifest)
        assertEquals(5, manifest!!.versionCode)
        assertEquals("1.2.3", manifest.versionName)
        assertEquals("arm-remote-v1.2.3.apk", manifest.apkFileName)
        assertEquals(upperHex.lowercase(), manifest.sha256Hex)

        assertNull(GitHubReleaseParser.normalizeSha256("sha256:short"))
        assertNull(GitHubReleaseParser.normalizeSha256("z".repeat(64)))
        assertNull(GitHubReleaseParser.normalizeSha256(""))
    }
}
