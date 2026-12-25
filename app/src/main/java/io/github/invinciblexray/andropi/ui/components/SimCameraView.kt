package io.github.invinciblexray.andropi.ui.components

import android.graphics.BitmapFactory
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.padding
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import androidx.compose.runtime.getValue
import androidx.compose.runtime.remember
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.text.style.TextAlign
import io.github.invinciblexray.andropi.sim.SimCameraState
import io.github.invinciblexray.andropi.ui.theme.Dimens
import io.github.invinciblexray.andropi.ui.theme.TextPrimary
import kotlinx.coroutines.flow.StateFlow

/** Simulator mode: shows the simulated rover's camera, the picture the app really works with. */
@Composable
fun SimCameraView(state: StateFlow<SimCameraState>, modifier: Modifier = Modifier) {
    val sim by state.collectAsStateWithLifecycle()
    val picture = remember(sim.jpeg) {
        sim.jpeg?.let { BitmapFactory.decodeByteArray(it, 0, it.size) }?.asImageBitmap()
    }
    Box(modifier = modifier.background(Color.Black), contentAlignment = Alignment.Center) {
        if (picture != null && sim.isStreaming()) {
            Image(
                bitmap = picture,
                contentDescription = "Simulated rover camera",
                contentScale = ContentScale.Fit,
                modifier = Modifier.fillMaxSize(),
            )
        } else {
            Text(
                sim.problem() ?: SimCameraState.NOT_STREAMING,
                style = MaterialTheme.typography.bodySmall,
                color = TextPrimary,
                textAlign = TextAlign.Center,
                modifier = Modifier.padding(Dimens.SpaceM),
            )
        }
    }
}
