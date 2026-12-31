package org.lflang.generator.c;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Collection;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.stream.Collectors;
import org.lflang.FileConfig;
import org.lflang.MessageReporter;
import org.lflang.generator.LFGeneratorContext;
import org.lflang.target.Target;
import org.lflang.target.TargetConfig;
import org.lflang.target.property.BuildCommandsProperty;
import org.lflang.target.property.CmakeIncludeProperty;
import org.lflang.target.property.CmakeInitIncludeProperty;
import org.lflang.target.property.CompileDefinitionsProperty;
import org.lflang.target.property.CompilerProperty;
import org.lflang.target.property.NoCompileProperty;
import org.lflang.target.property.PlatformProperty;
import org.lflang.target.property.TracePluginProperty;
import org.lflang.target.property.type.PlatformType.Platform;
import org.lflang.util.FileUtil;

/**
 * A compiler for federates that will execute on the local host. Instead of compiling a copy of the
 * runtime for each federate, this compiles the runtime once for each distinct runtime configuration
 * and links it to all the federates that have that configuration. All federates with the same
 * configuration are built by one CMake project, so they are configured together and compiled in
 * parallel.
 *
 * <p>The runtime is compiled from its sources in every build, so it is never out of date. The
 * generated sources of each federate still include everything needed to build that federate alone.
 *
 * @ingroup Generator
 */
public class CSharedRuntimeCompiler extends CCompiler {

  /** The name of the directory, relative to that of the federates, for the CMake projects. */
  private static final String PROJECTS_DIRECTORY = "local_federates";

  /** The configurations of a federate for which code has been generated. */
  public record Federate(FileConfig fileConfig, TargetConfig targetConfig) {}

  /** What has to be the same for two federates to be able to share a runtime. */
  private record RuntimeConfiguration(Map<String, String> definitions, List<String> cmakeOptions) {

    static RuntimeConfiguration of(Federate federate) {
      var definitions =
          new LinkedHashMap<>(federate.targetConfig.get(CompileDefinitionsProperty.INSTANCE));
      definitions.keySet().removeAll(CCmakeGenerator.PROGRAM_SPECIFIC_DEFINITIONS);
      return new RuntimeConfiguration(
          definitions, commonCmakeOptions(federate.targetConfig, federate.fileConfig));
    }
  }

  private final Path projectPath;
  private final List<Federate> federates;

  private CSharedRuntimeCompiler(
      Path projectPath, List<Federate> federates, MessageReporter messageReporter) {
    // The options obtained from these configurations are the same for all the federates.
    super(
        federates.get(0).targetConfig,
        federates.get(0).fileConfig,
        messageReporter, /*cppMode*/
        false);
    this.projectPath = projectPath;
    this.federates = federates;
  }

  /**
   * Return true if a federate with the given target configuration can use a shared runtime. This is
   * false if the federate is not to be compiled here or if it has settings that could affect how
   * the runtime is built in ways that are not known to the code generator.
   *
   * @param config The target configuration of the federate, before code has been generated for it.
   * @param generatedCmakeInclude The name of the cmake-include file generated for the federate.
   * @param context The context of the federation.
   */
  public static boolean isSupported(
      TargetConfig config, String generatedCmakeInclude, LFGeneratorContext context) {
    return config.target == Target.C
        // Other modes map compiler errors to LF code separately for each federate.
        && context.getMode() == LFGeneratorContext.Mode.STANDALONE
        && !config.get(NoCompileProperty.INSTANCE)
        && config.getOrDefault(PlatformProperty.INSTANCE).platform() == Platform.AUTO
        && config.getOrDefault(BuildCommandsProperty.INSTANCE).isEmpty()
        && !config.isSet(CompilerProperty.INSTANCE)
        && !config.isSet(TracePluginProperty.INSTANCE)
        && config.getOrDefault(CmakeInitIncludeProperty.INSTANCE).isEmpty()
        && config.getOrDefault(CmakeIncludeProperty.INSTANCE).stream()
            .allMatch(it -> Path.of(it).getFileName().toString().equals(generatedCmakeInclude));
  }

  /**
   * Compile the given federates.
   *
   * @param federates Federates for which {@link #isSupported} is true and for which code has been
   *     generated.
   * @param srcGenPath The directory that contains the generated sources of the federates.
   * @param context The context of the federation.
   * @return True if all federates have been compiled successfully.
   */
  public static boolean compile(
      Collection<Federate> federates, Path srcGenPath, LFGeneratorContext context)
      throws IOException {
    var reporter = context.getErrorReporter();
    var projectsPath = srcGenPath.resolve(PROJECTS_DIRECTORY);
    FileUtil.deleteDirectory(projectsPath, reporter);

    var groups =
        federates.stream()
            .collect(
                Collectors.groupingBy(
                    RuntimeConfiguration::of, LinkedHashMap::new, Collectors.toList()));
    var compilers = new ArrayList<CSharedRuntimeCompiler>();
    for (var group : groups.values()) {
      var projectPath = projectsPath.resolve("runtime_" + compilers.size());
      compilers.add(new CSharedRuntimeCompiler(projectPath, group, reporter));
    }
    for (var compiler : compilers) {
      if (!compiler.compile(context)) {
        reporter.nowhere().error("Compilation was unsuccessful.");
        for (var federate : federates) CUtil.deleteBinFiles(federate.fileConfig);
        return false;
      }
    }
    return true;
  }

  /** Compile the federates of this compiler. */
  private boolean compile(LFGeneratorContext context) throws IOException {
    for (var federate : federates) {
      // Remove what may be left from building this federate separately.
      FileUtil.deleteDirectory(
          federate.fileConfig.getSrcGenPath().resolve("build"), messageReporter);
    }
    FileUtil.writeToFile(
        CCmakeGenerator.generateSharedRuntimeCMakeCode(
            federates.stream().map(it -> it.fileConfig.getSrcGenPath()).toList(),
            targetConfig.get(CompileDefinitionsProperty.INSTANCE)),
        projectPath.resolve("CMakeLists.txt"));
    // No generator is needed because it is used only in modes that are not supported here.
    if (!runCCompiler(null, context)) return false;
    for (var federate : federates) removeLineDirectives(federate);
    return true;
  }

  /** Remove line directives, which are useful only for reporting errors during compilation. */
  private static void removeLineDirectives(Federate federate) throws IOException {
    var file =
        federate
            .fileConfig
            .getSrcGenPath()
            .resolve(getTargetFileName(federate.fileConfig.name, false, federate.targetConfig));
    var lines = Files.readAllLines(file);
    lines.removeIf(line -> line.stripLeading().startsWith("#line"));
    Files.write(file, lines);
  }

  @Override
  protected Path getProjectPath() {
    return projectPath;
  }

  @Override
  protected String getProjectName() {
    return federates.stream().map(it -> it.fileConfig.name).collect(Collectors.joining(", "));
  }

  @Override
  protected List<String> cmakeOptions() {
    var options = new ArrayList<>(commonCmakeOptions(targetConfig, fileConfig));
    options.add(FileUtil.toUnixString(projectPath));
    return options;
  }
}
