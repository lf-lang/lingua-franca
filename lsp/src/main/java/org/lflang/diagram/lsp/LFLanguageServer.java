package org.lflang.diagram.lsp;

import com.google.inject.Inject;
import de.cau.cs.kieler.klighd.lsp.KGraphDiagramUpdater;
import de.cau.cs.kieler.klighd.lsp.KGraphLanguageServerExtension;
import de.cau.cs.kieler.klighd.lsp.launch.AbstractLanguageServer;
import java.util.ArrayList;
import java.util.List;
import org.eclipse.emf.common.util.URI;
import org.eclipse.lsp4j.Hover;
import org.eclipse.lsp4j.HoverParams;
import org.eclipse.lsp4j.WorkDoneProgressCancelParams;
import org.eclipse.sprotty.IDiagramServer;
import org.eclipse.sprotty.xtext.ILanguageAwareDiagramServer;
import org.eclipse.xtext.ide.server.UriExtensions;
import org.eclipse.xtext.ide.server.hover.IHoverService;
import org.eclipse.xtext.util.CancelIndicator;

/**
 * The Lingua Franca language and diagram server.
 *
 * @author Peter Donovan
 * @ingroup LSP
 */
public class LFLanguageServer extends KGraphLanguageServerExtension {
  @Inject private UriExtensions uriExtensions;

  /** Re-synthesize and push diagram updates for all currently open diagrams. */
  public void refreshOpenDiagrams() {
    var manager = getDiagramServerManager();
    var updater = getDiagramUpdater();
    if (manager == null || !(updater instanceof KGraphDiagramUpdater kgraphUpdater)) {
      return;
    }
    List<URI> uris = new ArrayList<>();
    for (IDiagramServer server : manager.getDiagramServers()) {
      if (server instanceof ILanguageAwareDiagramServer aware) {
        String sourceUri = aware.getSourceUri();
        if (sourceUri != null && !sourceUri.isEmpty()) {
          uris.add(uriExtensions.toUri(sourceUri));
        }
      }
    }
    if (!uris.isEmpty()) {
      AbstractLanguageServer.addToMainThreadQueue(
          ignored -> kgraphUpdater.updateDiagrams2(uris));
    }
  }
  @Override
  public void cancelProgress(WorkDoneProgressCancelParams params) {
    Progress.cancel(params.getToken().getRight().intValue());
  }

  @Override
  protected Hover hover(HoverParams params, CancelIndicator cancelIndicator) {
    // This override is just a hacky little patch that is being applied downstream of the original
    // mistake and
    //  upstream of the ungraceful handling (IndexOutOfBoundsException) of said mistake. This patch
    // is applied here
    //  simply because it is easy. This would be done differently were it not for the fact that we
    // plan to rebuild
    //  this infrastructure from scratch anyway.
    try {
      return super.hover(params, cancelIndicator);
    } catch (IndexOutOfBoundsException e) {
      return IHoverService.EMPTY_HOVER; // Fail silently
    }
  }
}
