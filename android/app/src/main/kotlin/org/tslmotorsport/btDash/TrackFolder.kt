// Copyright (C) 2026 T. S. Lui <feelthesweetbeat@gmail.com>
// Developed with the help of Claude Code.
// SPDX-License-Identifier: GPL-3.0-or-later

package org.tslmotorsport.btDash

import android.content.Context
import android.net.Uri
import android.provider.DocumentsContract
import android.provider.DocumentsContract.Document
import telemetry.RefLap
import telemetry.TrackFile
import java.io.IOException

/** What the folder held. [problems] are lines to show, one for each file that could not be used. */
class Tracks(val tracks: List<TrackFile>, val refs: Map<String, RefLap>, val problems: List<String>)

/**
 * The folder of `.TRK` files the user picked, the same files as on the car's SD
 * card, with each track's reference lap beside it. Every call reads or writes
 * storage: not on the UI thread.
 */
class TrackFolder(context: Context, private val tree: Uri) {
    private val files = context.applicationContext.contentResolver
    private val root = DocumentsContract.getTreeDocumentId(tree)

    private fun list(): Map<String, Uri> {
        val found = LinkedHashMap<String, Uri>()
        files.query(DocumentsContract.buildChildDocumentsUriUsingTree(tree, root),
            arrayOf(Document.COLUMN_DOCUMENT_ID, Document.COLUMN_DISPLAY_NAME), null, null, null)?.use {
            while (it.moveToNext()) found[it.getString(1) ?: continue] = DocumentsContract.buildDocumentUriUsingTree(tree, it.getString(0))
        } ?: throw IOException("cannot be read")
        return found
    }

    private fun read(uri: Uri): ByteArray =
        files.openInputStream(uri)?.use { it.readBytes() } ?: throw IOException("cannot be read")

    fun load(): Tracks {
        val problems = ArrayList<String>()
        val all = try { list() } catch (e: Exception) { return Tracks(emptyList(), emptyMap(), listOf("The folder cannot be read: ${e.message}")) }
        fun find(name: String) = all.entries.firstOrNull { it.key.equals(name, true) }
        val tracks = ArrayList<TrackFile>()
        val refs = HashMap<String, RefLap>()
        for ((name, uri) in all.entries.filter { it.key.endsWith(".TRK", true) }.sortedBy { it.key.uppercase() }) {
            try {
                val t = TrackFile.parse(name, String(read(uri), Charsets.UTF_8))
                if (tracks.any { it.name.equals(t.name, true) }) { problems += "$name: ${t.name} is there twice"; continue }
                tracks += t
                // The phone's own first; else the car's, if the card's whole folder was copied.
                val own = find(RefLap.fileFor(name))
                val car = find(name.dropLast(4) + ".REF")
                for (f in listOfNotNull(own, car)) {
                    val r = if (f === own) RefLap.parse(String(read(f.value), Charsets.UTF_8)) else RefLap.parseCar(read(f.value))
                    if (r == null) problems += "${f.key}: damaged, not used"
                    else if (!r.track.equals(t.name, true)) problems += "${f.key}: is for ${r.track}, not used"
                    else { refs[t.name] = r; break }
                }
            } catch (e: Exception) {
                problems += "$name: ${e.message}"
            }
        }
        return Tracks(tracks, refs, problems)
    }

    /** Beside its track's file, over the last one. Throws if it could not be written. */
    fun save(trackFile: String, ref: RefLap) {
        val name = RefLap.fileFor(trackFile)
        val uri = list().entries.firstOrNull { it.key.equals(name, true) }?.value
            ?: DocumentsContract.createDocument(files, DocumentsContract.buildDocumentUriUsingTree(tree, root), "text/csv", name)
            ?: throw IOException("no file")
        files.openOutputStream(uri, "wt")?.use { it.write(ref.toCsv().toByteArray()) } ?: throw IOException("no file")
    }
}
