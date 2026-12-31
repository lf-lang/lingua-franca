package org.lflang.target.property;

/**
 * Directive for specifying a path to an external runtime library to link to instead of the default
 * one.
 */
public final class RuntimePathProperty extends StringProperty {

  /** Singleton target property instance. */
  public static final RuntimePathProperty INSTANCE = new RuntimePathProperty();

  private RuntimePathProperty() {
    super();
  }

  @Override
  public String name() {
    return "runtime-path";
  }

  //  public String value(GeneratorArguments args) {
  //    if (args.externalRuntimeUri() != null) {
  //      return Paths.get(args.externalRuntimeUri()).toString();
  //    }
  //    return null;
  //  }
}
