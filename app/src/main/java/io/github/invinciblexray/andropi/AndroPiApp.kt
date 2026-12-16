package io.github.invinciblexray.andropi

import android.app.Application
import android.content.Context
import io.github.invinciblexray.andropi.core.AndroPiController

/**
 * Process-wide application class holding the singleton [AndroPiController].
 */
class AndroPiApp : Application() {

  val controller: AndroPiController by lazy { AndroPiController(this) }

  companion object {
    fun controllerOf(context: Context): AndroPiController =
      (context.applicationContext as AndroPiApp).controller
  }
}

