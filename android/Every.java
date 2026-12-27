// SPDX-License-Identifier: MIT
/* On the device, as root or shell: CLASSPATH=every.dex app_process / Every INTERVAL SECONDS  - asks for a position every INTERVAL seconds and lists what comes, and when the receiver was on */
import android.content.Context;
import android.location.*;
import android.os.*;
public class Every {
	public static void main(String[] a) throws Exception {
		int every = Integer.parseInt(a[0]), seconds = Integer.parseInt(a[1]);
		Looper.prepareMainLooper();
		Class<?> at = Class.forName("android.app.ActivityThread");
		Object t = at.getMethod("systemMain").invoke(null);
		Context c = ((Context) at.getMethod("getSystemContext").invoke(t)).createPackageContext("com.android.shell", 0);
		LocationManager m = c.getSystemService(LocationManager.class);
		long start = SystemClock.elapsedRealtime();
		long[] on = new long[2];
		java.util.concurrent.Executor e = Runnable::run;
		m.registerGnssStatusCallback(e, new GnssStatus.Callback() {
			public void onStarted() { on[0] = SystemClock.elapsedRealtime(); System.out.printf("%6.1f s receiver on%n", (on[0] - start) / 1000.0); }
			public void onStopped() { long n = SystemClock.elapsedRealtime(); if (on[0] > 0) on[1] += n - on[0]; on[0] = 0; System.out.printf("%6.1f s receiver off%n", (n - start) / 1000.0); }
			public void onFirstFix(int ms) { System.out.printf("         first position after %.1f s%n", ms / 1000.0); }
		});
		m.requestLocationUpdates("gps", every * 1000L, 0f, e, l -> System.out.printf("%6.1f s position, accuracy %.0f m%n", (SystemClock.elapsedRealtime() - start) / 1000.0, l.getAccuracy()));
		new Handler(Looper.myLooper()).postDelayed(() -> {
			long n = SystemClock.elapsedRealtime();
			System.out.printf("receiver on for %.0f of %d s%n", (on[1] + (on[0] > 0 ? n - on[0] : 0)) / 1000.0, seconds);
			System.exit(0);
		}, seconds * 1000L);
		Looper.loop();
	}
}
