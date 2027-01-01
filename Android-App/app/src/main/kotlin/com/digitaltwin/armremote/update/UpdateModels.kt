package com.digitaltwin.armremote.update

data class AppReleaseInfo(
    val versionCode: Int?,
    val versionName: String,
    val tagName: String,
    val apkUrl: String,
    val apkFileName: String,
    val apkSizeBytes: Long,
    val sha256Hex: String?,
    val releaseNotes: String,
    val htmlUrl: String,
)

sealed interface UpdateStatus {
    data object Idle : UpdateStatus
    data object Checking : UpdateStatus
    data class UpToDate(val checkedAtMs: Long) : UpdateStatus
    data class Available(val release: AppReleaseInfo) : UpdateStatus
    data class Downloading(val release: AppReleaseInfo, val progressPercent: Int) : UpdateStatus
    data class Verifying(val release: AppReleaseInfo) : UpdateStatus
    data class ReadyToInstall(val release: AppReleaseInfo, val apkFilePath: String) : UpdateStatus
    data class Error(val message: String) : UpdateStatus
}

object UpdateVersionComparator {
    fun isNewer(
        currentVersionCode: Int,
        currentVersionName: String,
        remoteVersionCode: Int?,
        remoteVersionName: String,
    ): Boolean {
        if (remoteVersionCode != null && remoteVersionCode > 0) {
            return remoteVersionCode > currentVersionCode
        }
        val currentParts = parseNumericSegments(currentVersionName)
        val remoteParts = parseNumericSegments(remoteVersionName)
        val maxLen = maxOf(currentParts.size, remoteParts.size)
        for (i in 0 until maxLen) {
            val cur = currentParts.getOrElse(i) { 0 }
            val rem = remoteParts.getOrElse(i) { 0 }
            if (rem != cur) {
                return rem > cur
            }
        }
        return false
    }

    internal fun parseNumericSegments(raw: String): List<Int> {
        val cleaned = raw.trim()
            .removePrefix("v")
            .removePrefix("V")
            .substringBefore("-")
            .substringBefore("+")
        if (cleaned.isEmpty()) return listOf(0)
        return cleaned.split(".")
            .map { part -> part.filter { it.isDigit() }.toIntOrNull() ?: 0 }
            .ifEmpty { listOf(0) }
    }
}
