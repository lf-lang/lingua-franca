package org.lflang.tests.diagram;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Map;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.lflang.diagram.synthesis.styles.LinguaFrancaShapeExtensions;
import org.lflang.diagram.synthesis.util.HeatMapDataProvider;
import org.lflang.diagram.synthesis.util.HeatMapDataProvider.ReactionExecutionData;

/** Unit tests for heat map color computation and execution data storage. */
public class HeatMapTest {

  private static final long ONE_SECOND_NS = 1_000_000_000L;

  @BeforeEach
  @AfterEach
  public void clearProvider() {
    HeatMapDataProvider.getInstance().clear();
  }

  @Test
  public void testComputeHeatColorBoundsAndClamping() {
    assertArrayEquals(
        new int[] {0, 255, 0}, LinguaFrancaShapeExtensions.computeHeatColor(0L, 0L, ONE_SECOND_NS));
    assertArrayEquals(
        new int[] {255, 0, 0},
        LinguaFrancaShapeExtensions.computeHeatColor(ONE_SECOND_NS, 0L, ONE_SECOND_NS));
    assertArrayEquals(
        new int[] {255, 0, 0},
        LinguaFrancaShapeExtensions.computeHeatColor(2 * ONE_SECOND_NS, 0L, ONE_SECOND_NS));
    assertArrayEquals(
        new int[] {0, 255, 0}, LinguaFrancaShapeExtensions.computeHeatColor(500L, 1_000L, 1_000L));
    assertArrayEquals(
        new int[] {0, 255, 0}, LinguaFrancaShapeExtensions.computeHeatColor(500L, 1_000L, 5_000L));
  }

  @Test
  public void testComputeHeatColorLogGradient() {
    int[] fast = LinguaFrancaShapeExtensions.computeHeatColor(20_000L, 0L, ONE_SECOND_NS);
    int[] medium = LinguaFrancaShapeExtensions.computeHeatColor(500_000L, 0L, ONE_SECOND_NS);
    int[] hot = LinguaFrancaShapeExtensions.computeHeatColor(5_000_000L, 0L, ONE_SECOND_NS);

    assertArrayEquals(new int[] {122, 133, 0}, fast);
    assertArrayEquals(new int[] {161, 94, 0}, medium);
    assertArrayEquals(new int[] {190, 65, 0}, hot);

    assertTrue(fast[0] < medium[0] && medium[0] < hot[0]);
    assertTrue(fast[1] > medium[1] && medium[1] > hot[1]);
    assertEquals(0, fast[2]);
    assertEquals(0, medium[2]);
    assertEquals(0, hot[2]);
  }

  @Test
  public void testHeatMapDataProviderLifecycle() {
    HeatMapDataProvider provider = HeatMapDataProvider.getInstance();
    assertFalse(provider.hasData());
    assertEquals(0L, provider.getGlobalMinNanos());
    assertEquals(0L, provider.getGlobalMaxNanos());
    assertNull(provider.getExecutionData("fast", 0));

    provider.updateData(
        Map.of(
            HeatMapDataProvider.key("fast", 0),
            new ReactionExecutionData("fast", 0, 20_000L, 35_000L, 4L),
            HeatMapDataProvider.key("hot", 1),
            new ReactionExecutionData("hot", 1, 5_000_000L, 6_000_000L, 2L)));

    assertTrue(provider.hasData());
    assertEquals(20_000L, provider.getGlobalMinNanos());
    assertEquals(5_000_000L, provider.getGlobalMaxNanos());
    ReactionExecutionData hotData = provider.getExecutionData("hot", 1);
    assertNotNull(hotData);
    assertEquals("hot", hotData.getReactor());
    assertEquals(1, hotData.getIndex());
    assertEquals(5_000_000L, hotData.getAvgNs());
    assertEquals(6_000_000L, hotData.getMaxNs());
    assertEquals(2L, hotData.getCount());

    // updateData atomically replaces prior keys
    provider.updateData(
        Map.of(
            HeatMapDataProvider.key("medium", 0),
            new ReactionExecutionData("medium", 0, 500_000L, 700_000L, 3L)));
    assertNull(provider.getExecutionData("fast", 0));
    assertNotNull(provider.getExecutionData("medium", 0));

    provider.clear();
    assertFalse(provider.hasData());
    assertEquals(0L, provider.getGlobalMinNanos());
  }
}
