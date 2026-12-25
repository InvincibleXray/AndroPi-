package io.github.invinciblexray.andropi.ui.components

import android.os.SystemClock
import androidx.compose.runtime.Composable
import androidx.compose.runtime.State
import androidx.compose.runtime.produceState
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.compose.LocalLifecycleOwner
import androidx.lifecycle.repeatOnLifecycle
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.launch

private const val DISPLAY_MS = 100L

/**
 * For values that change many times a second and are only looked at. All of them are taken over at the
 * same ten moments of a second, so that the screen is drawn ten times and not once for each value. Nothing is taken
 * over while the app is not on the screen: on the rover the phone drives with its screen off.
 *
 * @param isUrgent (shown, new): true for a change the operator has to see at once, such as an emergency stop.
 */
@Composable
fun <T> StateFlow<T>.collectForDisplay(isUrgent: ((T, T) -> Boolean)? = null): State<T> {
    val flow = this
    val lifecycle = LocalLifecycleOwner.current.lifecycle
    return produceState(initialValue = flow.value, flow, lifecycle) {
        lifecycle.repeatOnLifecycle(Lifecycle.State.STARTED) {
            if (isUrgent != null) launch { flow.collect { if (isUrgent(value, it)) value = it } }
            while (true) {
                value = flow.value
                delay(DISPLAY_MS - SystemClock.uptimeMillis() % DISPLAY_MS)
            }
        }
    }
}
