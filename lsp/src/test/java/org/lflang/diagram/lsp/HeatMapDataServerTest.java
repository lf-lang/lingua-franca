package org.lflang.diagram.lsp;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.OutputStreamWriter;
import java.io.PrintWriter;
import java.net.Socket;
import java.nio.charset.StandardCharsets;
import java.util.Map;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.lflang.diagram.synthesis.util.HeatMapDataProvider;
import org.lflang.diagram.synthesis.util.HeatMapDataProvider.ReactionExecutionData;

/** Unit tests for {@link HeatMapDataServer} TCP JSON ingestion. */
public class HeatMapDataServerTest {

  private HeatMapDataServer server;

  @BeforeEach
  public void setUp() {
    HeatMapDataProvider.getInstance().clear();
  }

  @AfterEach
  public void tearDown() {
    if (server != null) {
      server.stop();
      server = null;
    }
    HeatMapDataProvider.getInstance().clear();
  }

  @Test
  public void testReceivesExecutionDataAndNotifiesListener() throws Exception {
    server = new HeatMapDataServer(0);
    CountDownLatch latch = new CountDownLatch(1);
    server.addListener(latch::countDown);
    server.start();
    assertTrue(server.getPort() > 0);

    try (Socket client = new Socket("127.0.0.1", server.getPort());
        PrintWriter writer =
            new PrintWriter(
                new OutputStreamWriter(client.getOutputStream(), StandardCharsets.UTF_8), true)) {
      writer.println(
          "{\"type\":\"register\",\"object\":{\"id\":0,\"description\":\"fast\",\"obj_type\":\"reactor\"}}");
      writer.println(
          "{\"type\":\"execution_data\",\"reactions\":["
              + "{\"reactor\":\"fast\",\"index\":0,\"avg_ns\":20000,\"max_ns\":30000,\"count\":3},"
              + "{\"reactor\":\"hot\",\"index\":1,\"avg_ns\":5000000,\"max_ns\":6000000,\"count\":2}"
              + "]}");

      assertTrue(latch.await(5, TimeUnit.SECONDS));
    }

    HeatMapDataProvider provider = HeatMapDataProvider.getInstance();
    assertTrue(provider.hasData());

    ReactionExecutionData fast = provider.getExecutionData("fast", 0);
    assertNotNull(fast);
    assertEquals(20_000L, fast.getAvgNs());
    assertEquals(30_000L, fast.getMaxNs());
    assertEquals(3L, fast.getCount());

    ReactionExecutionData hot = provider.getExecutionData("hot", 1);
    assertNotNull(hot);
    assertEquals(5_000_000L, hot.getAvgNs());
  }

  @Test
  public void testShutdownClearsDataAndNotifiesListener() throws Exception {
    HeatMapDataProvider.getInstance()
        .updateData(
            Map.of(
                HeatMapDataProvider.key("fast", 0),
                new ReactionExecutionData("fast", 0, 20_000L, 20_000L, 1L)));
    assertTrue(HeatMapDataProvider.getInstance().hasData());

    server = new HeatMapDataServer(0);
    CountDownLatch latch = new CountDownLatch(1);
    server.addListener(latch::countDown);
    server.start();

    try (Socket client = new Socket("127.0.0.1", server.getPort());
        PrintWriter writer =
            new PrintWriter(
                new OutputStreamWriter(client.getOutputStream(), StandardCharsets.UTF_8), true)) {
      writer.println("{\"type\":\"shutdown\"}");
      assertTrue(latch.await(5, TimeUnit.SECONDS));
    }

    assertFalse(HeatMapDataProvider.getInstance().hasData());
  }
}
