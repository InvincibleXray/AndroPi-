package io.github.invinciblexray.andropi.perception

import java.util.concurrent.Executors

/** Upper bound for waits that end as soon as the event happens; only a real failure takes this long. */
internal const val TEST_WAIT_S = 10L

/**
 * Mailbox with a normal-priority worker. The app's own worker runs below normal priority on purpose,
 * and on a busy Windows PC such a thread can wait more than 5 s for its first CPU slice.
 */
internal fun testPerceptionMailbox() = PerceptionMailbox(Executors.newSingleThreadExecutor())
