// SPDX-License-Identifier: MIT
/* On the device, as root or shell: CLASSPATH=nav.dex app_process / Nav SECONDS  - counts raw measurements, navigation messages and satellites that apps get from Android's location service */
import android.content.Context;
import android.location.*;
import android.os.*;
import java.util.*;
public class Nav {
	public static void main(String[] a) throws Exception {
		int seconds = Integer.parseInt(a[0]);
		Looper.prepareMainLooper();
		Class<?> at = Class.forName("android.app.ActivityThread");
		Object t = at.getMethod("systemMain").invoke(null);
		Context c = ((Context) at.getMethod("getSystemContext").invoke(t)).createPackageContext("com.android.shell", 0);
		LocationManager m = c.getSystemService(LocationManager.class);
		Map<String, Integer> n = new TreeMap<>();
		int[] k = new int[3];
		java.util.concurrent.Executor e = Runnable::run;
		System.out.println("navigation messages: " + m.registerGnssNavigationMessageCallback(e, new GnssNavigationMessage.Callback() {
			public void onGnssNavigationMessageReceived(GnssNavigationMessage x) {
				k[0]++;
				n.merge(String.format("type %x satellite %d page %d.%d: %d bytes, status", x.getType(), x.getSvid(), x.getMessageId(), x.getSubmessageId(), x.getData().length) + x.getStatus(), 1, Integer::sum);
			}
		}));
		System.out.println("measurements: " + m.registerGnssMeasurementsCallback(e, new GnssMeasurementsEvent.Callback() {
			public void onGnssMeasurementsReceived(GnssMeasurementsEvent x) { k[1]++; k[2] = Math.max(k[2], x.getMeasurements().size()); }
		}));
		Map<String, int[]> sky = new TreeMap<>();
		m.registerGnssStatusCallback(e, new GnssStatus.Callback() {
			public void onSatelliteStatusChanged(GnssStatus x) {
				Map<String, int[]> now = new TreeMap<>();
				for (int i = 0; i < x.getSatelliteCount(); i++) {
					int[] q = now.computeIfAbsent(new String[] { "?", "GPS", "SBAS", "GLONASS", "QZSS", "BeiDou", "Galileo", "NavIC" }[x.getConstellationType(i)], y -> new int[2]);
					q[0]++;
					q[1] += x.usedInFix(i) ? 1 : 0;
				}
				now.forEach((s, q) -> sky.merge(s, q, (y, z) -> new int[] { Math.max(y[0], z[0]), Math.max(y[1], z[1]) }));
			}
		});
		m.requestLocationUpdates("gps", 1000, 0f, e, l -> { });
		new Handler(Looper.myLooper()).postDelayed(() -> {
			System.out.println(k[1] + " events with measurements, up to " + k[2] + " satellites; " + k[0] + " navigation messages");
			sky.forEach((s, q) -> System.out.println("  " + s + ": at most " + q[0] + " satellites, " + q[1] + " used"));
			n.forEach((s, i) -> System.out.println("  " + s + " x" + i));
			System.exit(0);
		}, seconds * 1000L);
		Looper.loop();
	}
}
