package io.github.invinciblexray.andropi.ui.components

import android.os.SystemClock
import androidx.compose.runtime.Composable
import androidx.compose.runtime.State
import androidx.compose.runtime.produceState
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.launch

private const val DISPLAY_MS = 100L

/**
 * For values that change many times a second and are only looked at. All of them are taken over at the
 * same ten moments of a second, so that the screen is drawn ten times and not once for each value.
 *
 * @param isUrgent (shown, new): true for a change the operator has to see at once, such as an emergency stop.
 */
@Composable
fun <T> StateFlow<T>.collectForDisplay(isUrgent: ((T, T) -> Boolean)? = null): State<T> = produceState(initialValue = value, this) {
    val flow = this@collectForDisplay
    if (isUrgent != null) launch { flow.collect { if (isUrgent(value, it)) value = it } }
    while (true) {
        value = flow.value
        delay(DISPLAY_MS - SystemClock.uptimeMillis() % DISPLAY_MS)
    }
}
